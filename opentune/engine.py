"""A turbo-diesel at steady full load, from first principles and few fitted numbers.

One cylinder is integrated crank degree by crank degree (single zone, Wiebe heat release,
Woschni wall losses); the turbocharger closes the balance between what the compressor asks
for and the back pressure the turbine needs. Everything is vectorised: each argument may be
an array of candidates.

What it is good for: differences between two calibrations of the same engine. The absolute
figures inherit the fit (see `fit.py`), and the fit says how well it did.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np

LHV = 42.8e6            # J/kg, diesel
AFR = 14.5              # stoichiometric
R = 287.05
K_AIR = 1.4
K_EXH = 1.34


@dataclass(frozen=True)
class Geometry:
    cylinders: int
    bore: float                 # m
    stroke: float               # m
    rod: float                  # m
    compression: float
    ivc: float = -145.0         # deg after top dead centre
    evo: float = 130.0

    @property
    def swept(self) -> float:
        return np.pi / 4 * self.bore ** 2 * self.stroke


@dataclass(frozen=True)
class Params:
    """The fitted numbers, with the spread the robustness check gives them."""
    wall: float = 1.0           # multiplier on Woschni's coefficient
    burn: float = 1.0           # combustion length over the injection's
    tail: float = 18.0          # deg of mixing-controlled tail at 2000 rpm and lambda 1.3
    delay_ms: float = 0.35      # ignition delay with a pilot, hot and boosted
    ve: tuple = ((1000.0, 0.85), (4500.0, 0.85))    # volumetric efficiency by speed
    exhaust_loss: float = 0.15  # share of the gas-to-coolant difference lost before the sensor
    exhaust_speed: float = 0.0  # how that share grows per 1000 rpm above 2500 (empirical)
    turbo_eff: float = 0.50     # compressor x turbine x mechanical
    comp_eff: float = 0.72
    cooler: float = 0.80        # intercooler effectiveness
    back: float = 0.0           # kPa of exhaust back pressure per (g/s)^2 at 600 K after the turbine
    torque: float = 1.0         # the ECU's torque scale over the model's


@dataclass(frozen=True)
class Ambient:
    kpa: float = 99.0
    celsius: float = 15.0


@dataclass
class Point:
    """What one operating point gives; every field has the shape of the inputs."""
    rpm: np.ndarray
    q: np.ndarray               # mg per stroke
    boost: np.ndarray           # kPa absolute
    rail: np.ndarray            # bar
    soi: np.ndarray             # deg before top dead centre
    air: np.ndarray = field(default=None)       # mg per stroke
    lam: np.ndarray = field(default=None)
    inner: np.ndarray = field(default=None)     # N·m, as the ECU counts it: before friction
    torque: np.ndarray = field(default=None)    # N·m at the crankshaft
    kw: np.ndarray = field(default=None)
    bsfc: np.ndarray = field(default=None)      # g/kWh
    pmax: np.ndarray = field(default=None)      # bar
    egt: np.ndarray = field(default=None)       # deg C before the turbine, settled
    post_turbine: np.ndarray = field(default=None)  # deg C
    pre_turbine: np.ndarray = field(default=None)   # kPa
    pr: np.ndarray = field(default=None)        # compressor pressure ratio
    ca50: np.ndarray = field(default=None)      # deg after top dead centre
    p_comp: np.ndarray = field(default=None)    # bar at top dead centre with no combustion
    t_comp: np.ndarray = field(default=None)    # deg C, the same
    energy: dict = field(default=None)          # where the fuel's heat goes, shares that add up to 1

    @property
    def efficiency(self):
        """Brake efficiency: the share of the fuel's heat that reaches the crankshaft."""
        return self.energy["brake"]


class Engine:
    def __init__(self, geometry: Geometry, params: Params, duration_deg, drag, ambient: Ambient = Ambient(),
                 trim=lambda rpm: 1.0):
        """`duration_deg(rpm, mg, bar)`: injection length from the ECU's own injector map.
        `drag(rpm)`: friction and accessories, N·m. `trim(rpm)`: see `anchored`."""
        self.g, self.p, self.duration_deg, self.drag, self.ambient = geometry, params, duration_deg, drag, ambient
        self.trim = trim

    def with_params(self, **kw) -> "Engine":
        return Engine(self.g, replace(self.p, **kw), self.duration_deg, self.drag, self.ambient, self.trim)

    def at(self, ambient: Ambient) -> "Engine":
        return Engine(self.g, self.p, self.duration_deg, self.drag, ambient, self.trim)

    def anchored(self, stock: Point, inner, drag) -> tuple["Engine", np.ndarray]:
        """Makes the stock curve give exactly the inner torque and the total losses the ECU
        itself holds for it: from there on the model only has to get the differences right.
        The ECU's drag includes pumping and the high-pressure pump, which here depend on the
        calibration, so what is left for friction is the rest. Returns the correction made."""
        ratio = inner / stock.inner
        variable = stock.inner - stock.torque - self.drag(stock.rpm)
        rest = drag - variable
        rpm = stock.rpm
        return (Engine(self.g, self.p, self.duration_deg, lambda n: np.interp(n, rpm, rest), self.ambient,
                       lambda n: np.interp(n, rpm, ratio)), ratio - 1)

    # -- air ------------------------------------------------------------------------
    def charge_k(self, pr):
        t1 = self.ambient.celsius + 273.15
        hot = t1 * (1 + (np.maximum(pr, 1.0) ** ((K_AIR - 1) / K_AIR) - 1) / self.p.comp_eff)
        return hot - self.p.cooler * (hot - t1)

    def air_mg(self, rpm, boost):
        ve = np.interp(rpm, *zip(*self.p.ve))
        return ve * boost * 1e3 * self.g.swept / (R * self.charge_k(boost / self.ambient.kpa)) * 1e6

    # -- one cylinder ---------------------------------------------------------------
    def _cycle(self, rpm, air, q, rail, soi, boost, t2, fresh):
        """Gross indicated work (J), peak pressure (bar), wall heat (J), burnt heat (J), CA50."""
        g, p = self.g, self.p
        r, l = g.stroke / 2, g.rod
        area = np.pi / 4 * g.bore ** 2
        clearance = g.swept / (g.compression - 1)

        def volume(deg):
            a = np.radians(deg)
            return clearance + area * (r + l - r * np.cos(a) - np.sqrt(l * l - (r * np.sin(a)) ** 2))

        lam = fresh / (AFR * q)
        start = -soi + p.delay_ms * 6e-3 * rpm
        injected = self.duration_deg(rpm, q, rail)
        length = p.burn * injected + p.tail * (rpm / 2000) ** 0.5 * (0.45 / np.maximum(lam - 0.85, 0.08)) ** 0.5
        # never more fuel than there is air for; a few percent lost to soot and CO near lambda 1
        complete = np.minimum(lam, 1.0) * (1 - 0.06 * np.exp(-(np.maximum(lam, 1.0) - 1.0) / 0.10))
        heat = q * 1e-6 * LHV * complete
        m = 0.8                                     # Wiebe shape: diffusion burning after a pilot
        a_w = 6.0
        mass = (air * 1.03 + q) * 1e-6              # 3 % of residual gas
        t = t2 + 25.0
        step = 1.0
        deg = g.ivc
        v = volume(deg)
        pres = mass * R * t / v
        p_ivc, t_ivc, v_ivc = pres, t, v
        speed = 2 * g.stroke * rpm / 60
        work = np.zeros(np.broadcast(rpm, air, q, rail, soi).shape)
        wall, top = np.zeros_like(work), np.zeros_like(work)
        burnt = np.zeros_like(work)
        twall = 460.0
        bore_term = 3.26 * g.bore ** -0.2
        while deg < g.evo:
            v1 = volume(deg + step)
            y = np.clip((deg + step - start) / length, 0, None)
            x1 = 1 - np.exp(-a_w * y ** (m + 1))
            dq = heat * (x1 - burnt)
            burnt = x1
            motored = p_ivc * (v_ivc / v) ** 1.33
            w = 2.28 * speed + 3.24e-3 * g.swept * t_ivc / (p_ivc * v_ivc) * np.maximum(pres - motored, 0) * (deg > -30)
            h = bore_term * (pres / 1e3) ** 0.8 * np.maximum(t, 300) ** -0.55 * w ** 0.8
            surface = 2.6 * area + np.pi * g.bore * (v - clearance) / area
            dw = p.wall * h * surface * (t - twall) * step / (6 * rpm)
            k = 1.35 - 6e-5 * t + 1e-8 * t * t
            mid = pres * (v / v1) ** k                      # adiabatic step, then the heat
            pnew = mid + (k - 1) * (dq - dw) / v1
            work += (pres + pnew) / 2 * (v1 - v)
            wall += dw
            top = np.maximum(top, pnew)
            pres, v, deg = pnew, v1, deg + step
            t = pres * v / (mass * R)
        # expansion on to bottom dead centre and the compression before the valves close
        v_bdc = volume(180.0)
        work += (pres + boost * 1e3 * 1.3) / 2 * (v_bdc - v) - boost * 1e3 * (v_bdc - v_ivc)
        ca50 = start + length * (np.log(2) / a_w) ** (1 / (m + 1))
        squeeze = (v_ivc / clearance) ** 0.33
        return work, top / 1e5, wall, heat, ca50, p_ivc * squeeze * v_ivc / clearance / 1e5, t_ivc * squeeze - 273.15

    # -- the whole engine -------------------------------------------------------------
    def run(self, rpm, q, boost, rail, soi, fresh=None) -> Point:
        """`fresh`: measured fresh air, mg per stroke, where part of the charge is EGR."""
        rpm, q, boost, rail, soi = np.broadcast_arrays(*(np.asarray(x, float) for x in (rpm, q, boost, rail, soi)))
        g, p, amb = self.g, self.p, self.ambient
        pr = boost / (amb.kpa - 1.5 * (rpm / 4000) ** 2)        # the air filter's loss
        t2 = self.charge_k(pr)
        air = self.air_mg(rpm, boost)
        work, pmax, wall, heat, ca50, p_comp, t_comp = self._cycle(rpm, air, q, rail, soi, boost, t2, air if fresh is None else np.minimum(fresh, air))
        gas = (air + q) * 1e-6
        per_s = g.cylinders * rpm / 120
        # exhaust enthalpy: what came in, plus the fuel, less the work and the wall
        rise = (heat - wall - work) / gas
        t_ref = t2
        t3 = t_ref + rise / 1130.0                               # mean cp of the products, J/(kg K)
        t3 = t3 - (p.exhaust_loss + p.exhaust_speed * (rpm - 2500) / 1000) * (t3 - 380.0)
        # turbine: expansion that pays for the compressor
        flow = gas * per_s * 1e3                                 # g/s
        t1 = amb.celsius + 273.15
        comp = 1005 * t1 * (pr ** ((K_AIR - 1) / K_AIR) - 1) * air / (air + q)
        share = np.clip(comp / (p.turbo_eff * 1150 * t3), 0, 0.75)
        ratio = (1 - share) ** (-K_EXH / (K_EXH - 1))
        after = amb.kpa + p.back * flow ** 2
        p3 = ratio * after
        pump = (p3 - boost) * 1e3 * g.swept * g.cylinders / (4 * np.pi)
        inner = p.torque * self.trim(rpm) * work * g.cylinders / (4 * np.pi)
        # high-pressure pump: ideal hydraulic work over 80 %, with a fifth of leakage back
        hydraulic = 1.2 * q * 1e-6 / 0.83e3 * rail * 1e5 * g.cylinders / (4 * np.pi) / 0.8
        torque = inner - self.drag(rpm) - pump - hydraulic
        kw = torque * rpm / 9549.3
        fuel = q * 1e-3 * per_s * 3600                           # g/h
        per_nm = 4 * np.pi / g.cylinders / (q * 1e-6 * LHV)      # torque to share of the fuel's heat
        energy = {"brake": torque * per_nm, "friction": self.drag(rpm) * per_nm, "gas exchange": pump * per_nm,
                  "high-pressure pump": hydraulic * per_nm, "walls": wall / (q * 1e-6 * LHV),
                  "unburnt": 1 - heat / (q * 1e-6 * LHV)}
        energy["exhaust"] = 1 - sum(energy.values())             # and what the anchoring corrects
        return Point(rpm, q, boost, rail, soi, air, (air if fresh is None else fresh) / (AFR * q), inner, torque, kw,
                     fuel / np.maximum(kw, 1e-3), pmax, t3 - 273.15, t3 * (1 - share) - 273.15, p3, pr, ca50, p_comp, t_comp, energy)
