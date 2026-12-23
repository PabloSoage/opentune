"""Opel Astra J 1.7 CDTI, A17DTJ (110 hp), Denso on SH7059, AX36NCLSW420."""
from __future__ import annotations

import glob
import re

import numpy as np

from .. import fit
from ..ecu import A2L, Image
from ..injector import Injector
from ..engine import Ambient, Engine, Geometry, Params, Point
from ..search import Space, make_limits

DENSITY = 0.835                 # mg/mm3
# Rail and start of the main injection come each from four maps by speed and quantity, blended by
# coolant temperature. These are the last two, for 20 C and up to `from`, and from `to` on.
RAIL = dict(cooler="Rail_Target3_MAP", hot="Rail_Target4_MAP", span=(78, 83))
TIMING = dict(cooler="Sys_Var3F120Sf9_MAP", hot="Fn_RpmIq_09D008_MAP", span=(80, 85))
# The firmware adds corrections. Read in the emulator at full load: they follow speed alone, not
# fuel, boost, intake air or altitude. What it applies is held at 20 degrees.
ADDED = ([1400, 1600, 2000, 2300, 2500, 2800, 3000, 3250, 3500, 4000, 4400],
         [2.96, 3.0, 3.0, 2.99, 2.97, 2.78, 2.53, 1.48, 0.67, 0.09, 0.0])
CHANNELS = dict(coolant="0x0005", rpm="0x000C", q="0x3233", map="0x2002", maf="0x0010", egt="0x303A", rail="0x0023", egr="0x1152")


class Astra:
    name = "Opel Astra J 1.7 CDTI A17DTJ (Denso, AX36NCLSW420)"
    rpm = np.array([1400, 1600, 1800, 2000, 2300, 2500, 2800, 3000, 3250, 3500, 3750, 4000, 4200, 4400.0])
    geometry = Geometry(4, 0.079, 0.086, 0.135, 18.0)       # rod and compression: assumed
    ambient = Ambient(100, 20)
    spread = {"wall": 0.10, "tail": 0.20, "turbo_eff": 0.08, "back": 0.30, "cooler": 0.05, "burn": 0.10}
    # rail stays: once warm the factory already runs it at its own limit map
    space = Space(np.linspace(1.0, 1.60, 31), 9, np.array([1.0]), np.arange(0.0, 6.5, 1.0))
    launch, plateau = (1600, 2000), 2500
    coolant = 90.0              # C, for the full-load curves: an engine fully warm
    clutch = 330.0              # N·m, the owner's ceiling; 280 in first, second and reverse

    def __init__(self, files: dict):
        self.files = files
        self.a2l = A2L(files["a2l"])
        self.image = Image(files["stock"], self.a2l)
        self.injector = Injector(self.image.read("Inj_Time_MAP"), 0.1, DENSITY)        # ms, by MPa and mm3
        self.use(self.image)

    def use(self, image: Image):
        r = image.read
        self.q2trq = r("Trq_IqToTrq_MAP")
        self._opening = r("Inj_Time_MAP")
        self._soi, self._rail = ([r(m["cooler"]), r(m["hot"])] for m in (TIMING, RAIL))
        self.timing_rows = self._soi[1].x
        self._rail_top = r("Rail_Limit_MAP")
        self._boost = [r("Bst_Target_MAP"), r("Bst_Press_MAP")]
        self._ratio = r("Bst_PressRatioLim_MAP")
        self._filter = r("Boost_LdRPGEB_09A730_CUR")
        self._caps = [r("Lim_IqGear_u16_MAP"), r("Lim_IqGear_f32_MAP")]
        self._by_rail = r("Lim_IqRail_MAP")
        self._demand = r("Trq_DrvDem_G4_MAP")
        self._trq2iq = r("Trq_TrqToIq_MAP")
        return self

    def _blend(self, maps, span, rpm, mm3, coolant):
        hot = np.interp(self.coolant if coolant is None else coolant, span, (0, 1))
        return maps[0](rpm, mm3) * (1 - hot) + maps[1](rpm, mm3) * hot

    def soi(self, rpm, q, coolant=None):
        return np.minimum(self._blend(self._soi, TIMING["span"], rpm, q / DENSITY, coolant) + np.interp(rpm, *ADDED), 20)

    def rail(self, rpm, q, coolant=None):
        mm3 = q / DENSITY
        return np.minimum(self._blend(self._rail, RAIL["span"], rpm, mm3, coolant), self._rail_top(rpm, mm3)) * 10      # bar

    def inlet(self, rpm, q):
        """Pressure at the compressor, kPa: the ECU takes the air filter's loss off, by fuel x speed."""
        return self.ambient.kpa - self._filter(q / DENSITY * rpm)

    def boost(self, rpm, q):
        return np.minimum(self._boost[0](rpm, q / DENSITY), self._ratio(rpm, self.ambient.kpa) * self.inlet(rpm, q))

    def cap(self, rpm):
        """Full-load fuel in fourth, mm3: the lowest of demand and the two gear limits, and what
        the ECU allows for the rail pressure there is."""
        demand = self._trq2iq(rpm, self._demand(rpm, 100.0))
        q = np.minimum.reduce([demand] + [c(rpm, 4.0) for c in self._caps])
        return np.minimum(q, self._by_rail(rpm, self.rail(rpm, q * DENSITY) / 10))

    def curve(self, eng: Engine, mm3=None):
        q = (self.cap(self.rpm) if mm3 is None else mm3) * DENSITY
        rail = self.rail(self.rpm, q)
        return eng.run(self.rpm, self.injector.delivered(self._opening, q, rail), self.boost(self.rpm, q), rail, self.soi(self.rpm, q))

    def sibling(self, eng: Engine) -> Point:
        """The factory's 125 hp, 280 N·m version (A17DTR): same block, pistons, injectors, turbo and
        gearbox. It has these same maps but for the torque asked and the first gear limit, which
        it leaves open; the second one, equal in both, is what holds it."""
        q = self._caps[1](self.rpm, 4.0)
        return self.curve(eng, np.minimum(q, self._by_rail(self.rpm, self.rail(self.rpm, q * DENSITY) / 10)))

    @staticmethod
    def drag(rpm):
        """Total losses, assumed: they make the ECU's own torque map meet the 81 kW and 260 N·m
        of the data sheet."""
        return np.interp(rpm, [1000, 2000, 3000, 4000, 4500], [15, 20, 27, 35, 40])

    def _recordings(self):
        for f in sorted(glob.glob(self.files["recordings"])):
            z = np.load(f)
            have = {k[:-2] for k in z.files}
            if not {CHANNELS[k] for k in ("rpm", "q", "map", "maf", "egt")} <= have:
                continue
            clock = z[CHANNELS["rpm"] + "|t"]
            t = np.arange(clock[0], clock[-1], 0.5)
            yield {"t": t} | {k: np.interp(t, z[i + "|t"], z[i + "|v"]) if i in have else np.full(len(t), np.nan)
                              for k, i in CHANNELS.items()}

    def fit(self):
        eng = Engine(self.geometry, Params(back=0.006), lambda n, q, bar: self.injector.opening(bar, q / DENSITY) * 6e-3 * n,
                     self.drag, self.ambient)
        rec = list(self._recordings())
        every = lambda k: np.concatenate([r[k] for r in rec])
        rpm, q = every("rpm"), every("q")
        air = every("maf") * 1000 / np.maximum(rpm / 30, 1)
        full = (q > 48) & (np.nan_to_num(every("egr")) < 5) & (rpm > 1400)
        eng = eng.with_params(ve=fit.volumetric(eng, rpm, every("map"), air, full,
                                                [1400, 1600, 1800, 2000, 2250, 2500, 2800, 3200, 4000]))
        n, mm3 = (a.ravel() for a in np.meshgrid(np.array([1600, 2000, 2500, 3000, 3500, 4000.0]),
                                                 np.array([35, 40, 45, 50, 55.0])))
        x = mm3 * DENSITY
        eng, err = fit.efficiency(eng, n, x, self.boost(n, x), self.rail(n, x), self.soi(n, x), self.q2trq(n, mm3))
        runs = []
        for r in rec:
            r = {k: v[::4] for k, v in r.items()}
            x = np.maximum(r["q"] * DENSITY, 1.0)
            n = np.maximum(r["rpm"], 700)
            rail = np.where(np.isfinite(r["rail"]), r["rail"] * 10, self.rail(n, x, r["coolant"]))
            runs.append(dict(t=r["t"], rpm=n, q=x, boost=np.maximum(r["map"], 90), rail=np.maximum(rail, 250),
                             soi=self.soi(n, x, r["coolant"]), egt=r["egt"], fresh=np.maximum(r["maf"] * 3e4 / n, 60)))
        eng, lag, model, seen = fit.exhaust(eng, runs, "post_turbine")
        hot = seen > 400
        stock = self.curve(eng)
        eng, trim = eng.anchored(stock, self.q2trq(self.rpm, stock.q / DENSITY), self.drag(self.rpm))
        return eng, {"torque_rms_pct": float(np.sqrt((err ** 2).mean()) * 100),
                     "trim_pct": [round(float(v) * 100, 1) for v in trim],
                     "egt_bias_hot": float(np.median((model - seen)[hot])), "egt_points_hot": int(hot.sum()),
                     "egt_p90_all": float(np.percentile(abs(model - seen), 90)), "lag": [float(v) for v in lag]}

    def limits(self, stock, eng):
        """What the factory asks of these parts is what the 125 hp version asks, not the 110."""
        f = self.sibling(eng)
        most = lambda what: max(getattr(stock, what).max(), getattr(f, what).max())
        # the highest pressure ratio the factory lets this turbo work at (it does so at 95.5 kPa)
        boost = np.interp(self.rpm, self._ratio.x, self._ratio.z.max(axis=0)) * self.inlet(self.rpm, stock.q * 1.35)
        boost = np.where(self.rpm < 2000, 0, boost)         # below, the turbo has no more to give
        air = np.maximum(stock.air, f.air) * stock.rpm / 1000
        torque = np.interp(self.rpm, [1400, 1600, 2000, 2300], [stock.torque[0], stock.torque[1], self.clutch, self.clutch])
        return make_limits(self.rpm, stock, {
            "torque": torque, "boost": boost, "rail": self._rail_top(self.rpm, 70.0) * 10,
            "pmax": most("pmax") * 1.10,
            # above 640 the ECU itself starts cutting fuel; an engine where the 125 hp version would be past it is not real
            "post_turbine": max(640.0, f.post_turbine.max()),
            "egt": max(830.0, f.egt.max()),                                   # assumed: what Porsche allows its turbo of the same kind
            "pre_turbine": most("pre_turbine") * 1.30, "flow": air.max() * 1.25,       # assumed
            "lam": np.minimum(stock.lam, 1.15)}, free={"lam": np.minimum(np.minimum(stock.lam, f.lam), 1.25)}, proven=f)

    def write(self, image: Image, stock, tuned) -> list[tuple[str, int]]:
        done = []
        old, new = stock.q / DENSITY, tuned.q / DENSITY
        up = np.maximum(new - old, 0)
        inside = lambda x: (x >= self.rpm[0]) & (x <= self.rpm[-1])
        for name in ("Lim_IqGear_u16_MAP", "Lim_IqGear_f32_MAP"):
            t = image.read(name)
            want = np.interp(t.x, self.rpm, new)
            high = t.y >= 3                                 # first, second, reverse and neutral stay stock
            z = np.where(high[:, None] & inside(t.x), np.maximum(t.z, np.minimum(want, t.z + 32)), t.z)
            done.append((name, image.write(name, z)))
        inner = self.q2trq(self.rpm, new) * 1.01
        for g in range(3, 7):
            name = f"Trq_DrvDem_G{g}_MAP"
            t = image.read(name)
            rows = np.clip((t.y - 60) / 20, 0, 1)[:, None]  # only the last part of the pedal
            want = np.where(inside(t.x), np.interp(t.x, self.rpm, inner), 0)
            done.append((name, image.write(name, t.z + rows * np.maximum(want - t.z, 0))))
        for name in ("Bst_Target_MAP", "Bst_Press_MAP"):
            t = image.read(name)
            gap = np.maximum(tuned.boost - t(self.rpm, new), 0) if name == "Bst_Target_MAP" else \
                np.maximum(tuned.boost - self.boost(self.rpm, tuned.q), 0)
            done.append((name, image.write(name, lifted(t, self.rpm, old, new, gap))))
        # pressure ratio: sea level gets what the factory gives at 95.5 kPa, and no more
        name = "Bst_PressRatioLim_MAP"
        t = image.read(name)
        need = np.where(inside(t.x), np.interp(t.x, self.rpm, tuned.boost / self.inlet(self.rpm, tuned.q)) * 1.004, 0)
        need = np.minimum(need, t.z.max(axis=0))
        done.append((name, image.write(name, np.where((t.y >= 95)[:, None], np.maximum(t.z, need), t.z))))
        early = np.maximum(tuned.soi - self.soi(self.rpm, tuned.q), 0)
        if early.max() > 0.05:
            for name in (TIMING["cooler"], TIMING["hot"]):
                done.append((name, image.write(name, lifted(image.read(name), self.rpm, old, new, early))))
        # fuel allowed by rail pressure: only from 90 % of the pressure asked for, so a rail that
        # does not keep up still cuts fuel as it does now
        for name in ("Lim_IqRail_MAP", "Lim_IqPressSf7_MAP"):
            t = image.read(name)
            want, asked = (np.where(inside(t.x), np.interp(t.x, self.rpm, y), z) for y, z in ((new * 1.01, 0), (tuned.rail / 10, 1e9)))
            done.append((name, image.write(name, np.where(t.y[:, None] >= asked * 0.9, np.maximum(t.z, want), t.z))))
        gap = np.maximum(tuned.rail - self.rail(self.rpm, tuned.q), 0) / 10
        for name in (RAIL["cooler"], RAIL["hot"]):
            t = image.read(name)
            done.append((name, image.write(name, lifted(t, self.rpm, old, new, gap))))
        done.append(("fuel raised, mm3 (max)", int(round(up.max()))))
        return done


def lifted(t, rpm, q_from, q_to, delta):
    lo, hi, d = (np.interp(t.x, rpm, v) for v in (q_from * 0.85, q_to, delta))
    hi = np.minimum(hi, t.y[-1])                            # the map may end before the new full load
    lo = np.minimum(lo, hi * 0.9)
    d = np.where((t.x < rpm[0]) | (t.x > rpm[-1]), 0, d)
    return t.z + d * np.clip((t.y[:, None] - lo) / np.maximum(hi - lo, 1), 0, 1)
