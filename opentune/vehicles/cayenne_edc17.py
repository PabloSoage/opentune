"""Porsche Cayenne diesel, 3.0 V6, Bosch EDC17CP44, program 1248."""
from __future__ import annotations

import glob

import numpy as np

from .. import fit, logs
from ..ecu import A2L, Image
from ..injector import Injector
from ..engine import Ambient, Engine, Geometry, Params
from ..search import Space, make_limits

CHARGE_C = 40                   # air after the intercooler at full load on that day: assumed
DENSITY = 0.83                  # mg/mm3
# Torque limits by ambient pressure and speed: siblings chosen by operating mode.
LIMITS = [0x8032D448, 0x8032D6EC, 0x8032D85A, 0x8032D9C8, 0x8032DB36, 0x8032DCA4,
          0x8038D070, 0x8038D314, 0x8038D482, 0x8038D5F0, 0x8038D75E, 0x8038D8CC,
          0x8038F97C, 0x8038FC20, 0x8038FD8E, 0x8038FEFC, 0x8039006A, 0x803901D8]
READ = LIMITS.index(0x8038FC20)     # the one this car's coding reads (seen in the emulator)
SPEED_LIMITS = [0x8032DEA6, 0x8038DACE, 0x803903DA]
GEARBOX = ["Tra_trqInMax_C", *(f"Tra_trqMaxGear{g}_CUR" for g in "123456789R")]
BOOST = [0x80303A30, 0x80303C74, 0x80303EB8, 0x803040FC, 0x80304340, 0x80304584, 0x803047C8, 0x80304C50,
         0x803037EC, 0x803050EC]        # the last two: the targets corrected for air temperature

# Start of the main injection by speed and quantity: siblings chosen by operating mode and temperature.
TIMING = [0x80295242, 0x80295486, 0x802956ca, 0x8029590e, 0x80295d96, 0x8029621e, 0x802a649a, 0x802a66de,
          0x802a6922, 0x802a6b66, 0x802a6daa, 0x802a6fee, 0x802a7232, 0x802a7476, 0x802a78fe, 0x802a8006,
          0x802a824a, 0x802a848e, 0x802a86d2, 0x802a8916, 0x802a8b5a, 0x802a8d9e, 0x802a8fe2, 0x802a9226,
          0x802b2ebe, 0x802b35c6, 0x802b380a, 0x802b3a4e, 0x802b3c92, 0x802b3ed6, 0x802b411a, 0x802b435e,
          0x802b45a2, 0x80336da4, 0x80336f60, 0x803371a4, 0x803373e8, 0x803375a4, 0x803377e8, 0x80337a2c,
          0x80337c70, 0x80337eb4, 0x803380f8, 0x8033833c, 0x80338580, 0x803387c4, 0x80338a08, 0x80338c4c]
TIMING_READ = 0x802B3A4E            # the one read at full load, warm (found by bisection in the emulator)
CEILING = {"addr": 0x80306AF4, "x": 0.5, "y": 1, "z": 1}       # hPa by speed and ambient hPa
CEILINGS = [CEILING, CEILING | {"addr": 0x80348168}]           # and the fallback one, also in force


def timing(addr):
    return {"addr": addr, "x": 0.5, "y": 0.01, "z": 45 / 2048}     # degrees


OPENING = "InjVlv_tiETPoI10_MAP"    # injector opening, us, by hPa and mm3


def limit(addr):
    # the torque limits' speed axis is stored in half revolutions, as every speed here
    return {"addr": addr, "x": 1, "y": 0.5, "z": 0.1}


class Cayenne:
    name = "Porsche Cayenne 3.0 V6 TDI (EDC17CP44, 1248TDFD)"
    rpm = np.arange(1500, 4501, 250.0)
    geometry = Geometry(6, 0.083, 0.0914, 0.160, 16.8)      # rod: assumed
    ambient = Ambient(99, 12)                               # the recordings' day
    spread = {"wall": 0.10, "tail": 0.20, "turbo_eff": 0.08, "back": 0.15, "cooler": 0.05, "burn": 0.10,
              "exhaust_speed": 1.0}         # only one hot pull recorded above 3000 rpm
    space = Space(np.linspace(1.0, 1.36, 19), 9, np.array([1.0, 1.03, 1.06]), np.arange(0.0, 6.5, 1.0))
    launch, plateau = (1500, 2000), 2500

    def __init__(self, files: dict):
        self.files = files
        self.a2l = A2L(files["a2l"])
        self.image = Image(files["stock"], self.a2l)
        self.injector = Injector(self.image.read(OPENING), 1000, DENSITY)
        self.use(self.image)

    # -- the calibration's full-load curve ------------------------------------------
    def use(self, image: Image):
        """Takes the setpoints from this image (stock, or another tune to be judged)."""
        r = image.read
        self.trq2q = r("PhyMod_trq2qBas_MAP")
        self._soi = r(timing(TIMING_READ))
        self._opening = r(OPENING)
        self.timing_rows = self._soi.x
        self._rail = r("Rail_pSetPointBas0_MAP")
        # at full load the ECU reads the second of these maps (seen in the emulator)
        self._boost = r({"addr": BOOST[1], "x": 0.5, "y": 0.01, "z": 1})
        self._ceiling = r(CEILING).z.max()
        # Boost that takes the turbo to its top speed, less what the day's temperatures take off
        self._turbo_speed = r("PCR_pMaxDesSpd_CUR")
        self._heat = float(r("PCR_pMaxDesEnvT_CUR")(self.ambient.celsius) + r("PCR_pMaxDesIAT_CUR")(CHARGE_C))
        self._tables = [r(limit(a)) for a in LIMITS]
        self._gearbox = float(r("Tra_trqInMax_C").z)
        return self

    def soi(self, rpm, q):
        return self._soi(rpm, q)

    def rail(self, rpm, q):
        return self._rail(rpm, q) / 1000                    # bar

    def boost(self, rpm, q):
        return np.minimum(np.minimum(self._boost(rpm, q), self._ceiling), self.overspeed(rpm)) / 10

    def overspeed(self, rpm):
        """The factory's protection of the turbo against overspeed, hPa."""
        return self._turbo_speed(rpm) + self._heat

    def curve(self, eng: Engine, inner=None):
        """Full load as this calibration delivers it."""
        inner = self._tables[READ](950, self.rpm) if inner is None else inner
        q = self.trq2q(self.rpm, inner)
        rail = self.rail(self.rpm, q)
        return eng.run(self.rpm, self.injector.delivered(self._opening, q, rail), self.boost(self.rpm, q), rail, self.soi(self.rpm, q))

    @staticmethod
    def drag(rpm):
        """Total losses as the ECU publishes them (recorded), N·m."""
        return np.interp(rpm, [1000, 1500, 2600, 3300, 3950, 4500], [47, 51.5, 58, 67.5, 75.3, 83])

    # -- the engine -----------------------------------------------------------------
    def fit(self):
        """Returns the fitted engine and a report of how well it fits."""
        eng = Engine(self.geometry, Params(), lambda n, q, bar: self.injector.opening(bar, q / DENSITY) * 6e-6 * n,
                     self.drag, self.ambient)
        channels = dict(rpm=["PID 0C", "0x133B"], trq=["0x1047"], boost=["0x1057", "PID 70.1"], air=["0x1026"],
                        egt=["PID 78"], rail=["PID 6D.1"], dpf=["PID 7A"], maf=["PID 10"])
        rec = [t for f in sorted(glob.glob(self.files["recordings"])) if (t := logs.table(f, channels, "rpm", 1.2))]
        every = lambda k: np.concatenate([t[k] for t in rec])
        ve = fit.volumetric(eng, every("rpm"), every("boost") / 10, every("air"), every("trq") > 420,
                            [1250, 1750, 2250, 2900, 4100])
        flow, dpf = every("maf"), every("dpf") / 10
        ok = np.isfinite(flow + dpf) & (flow > 60)
        eng = eng.with_params(ve=ve, back=float(np.median(dpf[ok] / flow[ok] ** 2)))

        n, t = (a.ravel() for a in np.meshgrid(np.array([1500, 1750, 2000, 2500, 3000, 3500, 4000.0]),
                                               np.array([350, 400, 470, 540, 600.0])))
        ok = t <= self._tables[READ](950, n) + 45
        n, t = n[ok], t[ok]
        q = self.trq2q(n, t)
        eng, err = fit.efficiency(eng, n, q, self.boost(n, q), self.rail(n, q), self.soi(n, q), t)

        driven = Image(self.files["driven"], self.a2l)      # the calibration in the car while recording
        there = {"trq2q": driven.read("PhyMod_trq2qBas_MAP"), "soi": driven.read(timing(TIMING_READ))}
        runs = []
        for s in rec:
            ok = np.isfinite(s["rpm"] + s["trq"] + s["boost"] + s["rail"] + s["egt"] + s["air"])
            if ok.sum() < 100:
                continue
            s = {k: v[ok] for k, v in s.items()}
            q = np.maximum(there["trq2q"](s["rpm"], s["trq"]), 1.5)
            asked, q = q, self.injector.delivered(driven.read(OPENING), q, s["rail"])
            runs.append(dict(t=s["t"], rpm=np.maximum(s["rpm"], 700), q=q, boost=s["boost"] / 10, rail=s["rail"],
                             soi=there["soi"](s["rpm"], asked), egt=s["egt"], fresh=s["air"]))
        eng, lag, model, seen = fit.exhaust(eng, runs)
        hot = seen > 600
        eng, trim = eng.anchored(self.curve(eng), self._tables[READ](950, self.rpm), self.drag(self.rpm))
        return eng, {"torque_rms_pct": float(np.sqrt((err ** 2).mean()) * 100),
                     "trim_pct": [round(float(x) * 100, 1) for x in trim],
                     "egt_bias_hot": float(np.median((model - seen)[hot])), "egt_points_hot": int(hot.sum()),
                     "egt_p90_all": float(np.percentile(abs(model - seen), 90)), "lag": [float(x) for x in lag]}

    # -- what the parts may take ------------------------------------------------------
    def limits(self, stock, eng=None):
        high = self.image.read(CEILING)
        # The factory lets this turbo work at a higher pressure ratio at altitude than at sea
        # level: that ratio, here, is the turbo's own ceiling. It needs air to spin up first.
        ratio = np.interp(self.rpm, high.x, (high.z / high.y[:, None]).max(axis=0))
        boost = np.minimum(np.minimum(ratio, 2.9) * self.ambient.kpa, 280.0)
        # and never past the factory's own overspeed limit, which is not touched
        boost = np.minimum(boost, self.overspeed(self.rpm) / 10)
        boost = np.where(self.rpm < 2000, 0, boost)         # below, the turbo has no more to give
        air = stock.air * stock.rpm / 1000
        return make_limits(self.rpm, stock, {
            "torque": np.interp(self.rpm, [1500, 1750, 2000], [stock.torque[0], 620, 620]),       # a commercial stage 1 for this engine
            # the factory cuts torque from 810 to 830 C; the model has stock itself above that, so: no hotter than stock
            "boost": boost, "rail": 2000.0, "pmax": stock.pmax.max() * 1.10, "egt": 830.0,
            "pre_turbine": stock.pre_turbine.max() * 1.12, "flow": air.max() * 1.12,
            "lam": np.minimum(stock.lam, 1.08)}, free={"lam": np.minimum(stock.lam, 1.12)})

    # -- writing ----------------------------------------------------------------------
    def write(self, image: Image, stock, tuned) -> list[tuple[str, int]]:
        """Asks this curve of the ECU through its own limiters. Torque stays in the ECU's own
        scale, so its displays, the gearbox and stability control are told the truth."""
        name = "PhyMod_trq2qBas_MAP"
        done = [(name, image.write(name, self._torque_corner(image.read(name), stock, tuned)))]
        full = image.read(name)
        steps = np.linspace(100, full.y[-1], 400)
        want = np.array([np.interp(q, np.maximum.accumulate(full(np.full(400, n), steps)), steps)
                         for n, q in zip(tuned.rpm, tuned.q)])
        for a in LIMITS:
            t = image.read(limit(a))
            now = t(950, t.y)
            new = np.where((t.y >= self.rpm[0]) & (t.y <= self.rpm[-1]), np.interp(t.y, self.rpm, want), now)
            gain = np.maximum(new - now, 0)
            # full gain at sea level, none from 800 hPa down: the altitude protection stays
            z = t.z + np.outer(gain, np.clip((t.x - 800) / 150, 0, 1))
            done.append((f"torque limit {a:#x}", image.write(limit(a), z)))
        for a in SPEED_LIMITS:
            ref = {"addr": a, "kind": "CURVE16", "x": 0.5, "z": 0.1}
            c = image.read(ref)
            inside = (c.x >= self.rpm[0]) & (c.x <= self.rpm[-1])
            done.append((f"speed limit {a:#x}", image.write(ref, np.where(inside, np.maximum(c.z, np.interp(c.x, self.rpm, want) * 1.01), c.z))))
        top = float(np.ceil(tuned.torque.max() / 5) * 5)
        if top > self._gearbox:
            for name in GEARBOX:
                z = image.read(name).z
                done.append((name, image.write(name, np.maximum(z, top))))
        delta = np.maximum(tuned.boost - self.boost(tuned.rpm, tuned.q), 0) * 10
        for a in BOOST:
            ref = {"addr": a, "x": 0.5, "y": 0.01, "z": 1}
            done.append((f"boost {a:#x}", image.write(ref, raised(image.read(ref), self.rpm, stock.q, tuned.q, delta))))
        for ref in CEILINGS:
            c = image.read(ref)
            sea = np.clip((c.y - 850) / 100, 0, 1)[:, None]
            need = np.interp(c.x, self.rpm, tuned.boost * 10, left=0, right=0)
            done.append((f"boost ceiling {ref['addr']:#x}", image.write(ref, np.maximum(c.z, np.minimum(need, c.z + 200) * sea))))
        early = np.maximum(tuned.soi - self.soi(tuned.rpm, tuned.q), 0)
        if early.max() > 0.05:
            for a in TIMING:
                done.append((f"timing {a:#x}", image.write(timing(a), raised(image.read(timing(a)), self.rpm, stock.q, tuned.q, early))))
        extra = np.maximum(tuned.rail - self.rail(tuned.rpm, tuned.q), 0) * 1000
        for name in [f"Rail_pSetPointBas{i}_MAP" for i in (0, 10, 11)]:
            t = image.read(name)
            done.append((name, image.write(name, np.minimum(raised(t, self.rpm, stock.q, tuned.q, extra), max(t.z.max(), 2.0e6)))))
        return done

    def _torque_corner(self, t, stock, tuned):
        """Torque to fuel, above the stock full load. The factory left that corner flat, never
        having to use it: asking for more torque there brings no more fuel. It is filled with
        the torque the model gives for each quantity, so what the ECU reports stays true.
        (Stretching the torque axis instead also brings the fuel, but hides the torque.)"""
        z = t.z.copy()
        for j, n in enumerate(t.x):
            if not self.rpm[0] <= n <= self.rpm[-1]:
                continue
            t0, t1, q0, q1 = (float(np.interp(n, self.rpm, v)) for v in (stock.inner, tuned.inner, stock.q, tuned.q))
            # The ECU counts no torque above the end of this axis (650 N·m before losses). What a
            # curve needs past it is asked for at the end, and reported that much short.
            t1 = min(t1, float(t.y[-1]))
            if t1 - t0 < 12 and q1 <= self.trq2q(n, t1) + 0.2:
                continue                                    # that part of the map is in use already
            t0 = min(t0, t1 - 5)
            above = t.y > t0
            z[above, j] = np.maximum(z[above, j], q0 + (t.y[above] - t0) * (q1 - q0) / (t1 - t0))
            up = int(np.searchsorted(t.y, t1))              # exact at the new full load
            w = (t1 - t.y[up - 1]) / (t.y[up] - t.y[up - 1])
            if w > 0.2:
                z[up, j] = (q1 - (1 - w) * z[up - 1, j]) / w
            z[:, j] = np.maximum.accumulate(z[:, j])
        return z


def raised(t, rpm, q_from, q_to, delta):
    """A map (speed x fuel) lifted by `delta` at each speed: nothing below the old full load
    less 15 %, everything from the new full load up."""
    lo, hi, d = (np.interp(t.x, rpm, v) for v in (q_from * 0.85, q_to, delta))
    hi = np.minimum(hi, t.y[-1])                            # the map may end before the new full load
    lo = np.minimum(lo, hi * 0.9)
    d = np.where((t.x < rpm[0]) | (t.x > rpm[-1]), 0, d)
    return t.z + d * np.clip((t.y[:, None] - lo) / (hi - lo), 0, 1)
