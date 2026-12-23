"""The search: every combination of fuel, boost, rail and timing at each speed, and the best
one for each level of effort asked of the parts.

Effort 0 keeps every part inside what the stock calibration already asks of it somewhere in
the full-load curve. Effort 1 goes to the hard limits of the vehicle profile. In between the
limits move linearly, which gives a curve of power against effort. The optimum offered weighs
the power gained against a cost that grows with the square of the effort (see `optimum`).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .engine import Engine, Point

# what is watched, and whether the limit is a ceiling (+1) or a floor (-1)
WATCHED = {"torque": 1, "boost": 1, "rail": 1, "pmax": 1, "egt": 1, "pre_turbine": 1, "flow": 1, "lam": -1}


def measure(p: Point, what: str) -> np.ndarray:
    return p.air * p.rpm / 1000 if what == "flow" else getattr(p, what)


@dataclass
class Limits:
    """Per part, the value stock reaches (`base`) and the one never to pass (`hard`), by speed."""
    rpm: np.ndarray
    base: dict
    hard: dict

    def at(self, what: str, rpm, effort: float):
        b = np.interp(rpm, self.rpm, self.base[what])
        h = np.interp(rpm, self.rpm, self.hard[what])
        return b + effort * (h - b)

    def excess(self, p: Point, effort: float) -> dict:
        """How far each part is past its limit, as a share of it; negative is room left."""
        return {w: s * (measure(p, w) / self.at(w, p.rpm, effort) - 1) for w, s in WATCHED.items()}


def make_limits(rpm, stock: Point, hard: dict, free: dict | None = None) -> Limits:
    """`hard`: a number or an array per part, as absolute values. Parts judged over the whole
    curve take the stock maximum as base; boost is judged speed by speed. `free` replaces a base."""
    base, top = {}, {}
    for w, sign in WATCHED.items():
        m = measure(stock, w)
        base[w] = m.copy() if w == "boost" else np.full(len(rpm), m.max() if sign > 0 else m.min())
        if free and w in free:
            base[w] = np.broadcast_to(np.asarray(free[w], float), base[w].shape).copy()
        h = np.broadcast_to(np.asarray(hard[w], float), base[w].shape)
        top[w] = np.maximum(h, base[w]) if sign > 0 else np.minimum(h, base[w])
    return Limits(np.asarray(rpm, float), base, top)


@dataclass
class Space:
    """What is tried around stock at each speed."""
    fuel: np.ndarray            # factors on the stock quantity
    boost_steps: int            # from stock to the hard limit
    rail: np.ndarray            # factors
    timing: np.ndarray          # degrees of advance over the stock map


def candidates(eng: Engine, maps, rpm, stock: Point, limits: Limits, space: Space) -> list[Point]:
    """Every combination, one Point of arrays per speed."""
    out = []
    for i, n in enumerate(rpm):
        q = stock.q[i] * space.fuel
        b = np.linspace(stock.boost[i], limits.hard["boost"][i], space.boost_steps)
        q, b, r, d = (a.ravel() for a in np.meshgrid(q, b, space.rail, space.timing, indexing="ij"))
        rail = np.minimum(maps.rail(n, q) * r, limits.hard["rail"][i])
        out.append(eng.run(np.full(len(q), n), q, b, rail, maps.soi(n, q) + d))
    return out


def best(cands: list[Point], limits: Limits, effort: float, tolerance=0.004) -> np.ndarray:
    """Per speed, the index of the candidate with most torque inside the limits. Among those
    within `tolerance` of it, the one that burns less and strains less."""
    pick = []
    for c in cands:
        over = limits.excess(c, effort)
        worst = np.max(list(over.values()), axis=0)
        ok = worst <= 1e-4
        if not ok.any():
            ok = worst <= worst.min() + 1e-6
        near = ok & (c.torque >= c.torque[ok].max() * (1 - tolerance))
        cost = c.bsfc / 200 + 0.5 * c.boost / limits.at("boost", c.rpm, 1) + 0.2 * c.rail / limits.at("rail", c.rpm, 1)
        pick.append(int(np.argmin(np.where(near, cost, np.inf))))
    return np.array(pick)


def smooth(y, floor=None):
    """A curve without corners that never rises above the original (so never past a limit)."""
    y = np.asarray(y, float)
    pad = np.concatenate([[2 * y[0] - y[1]], y, [2 * y[-1] - y[-2]]])
    s = np.minimum(y, (pad[:-2] + 2 * pad[1:-1] + pad[2:]) / 4)
    return s if floor is None else np.maximum(s, np.minimum(floor, y))


def curve(eng: Engine, maps, cands, limits: Limits, rpm, stock: Point, effort: float) -> Point:
    """The best curve for an effort, smoothed and run again as a whole."""
    k = best(cands, limits, effort)
    get = lambda f: np.array([getattr(c, f)[i] for c, i in zip(cands, k)])
    q = smooth(smooth(get("q")), stock.q)
    boost = np.maximum(get("boost"), stock.boost)
    ratio = np.array([c.rail[i] / maps.rail(n, c.q[i]) for c, i, n in zip(cands, k, rpm)])
    d = np.array([c.soi[i] - maps.soi(n, c.q[i]) for c, i, n in zip(cands, k, rpm)])
    rail = np.minimum(maps.rail(rpm, q) * smooth(ratio), limits.hard["rail"])
    return eng.run(rpm, q, boost, rail, maps.soi(rpm, q) + smooth(d))


def optimum(effort, kw, kw_stock, weight=1.0) -> int:
    """Where one more step of effort costs more than it gives. The gain counts as a share of the
    gain at full effort; the cost is `weight` x effort squared, because wear grows faster than
    load. That square is a judgement, not a measurement: `weight` is there to change it."""
    kw = np.asarray(kw, float)
    return int(np.argmax((kw - kw_stock) / max(kw.max() - kw_stock, 1e-9) - weight * np.asarray(effort, float) ** 2))


def robustness(eng: Engine, limits_of, stock: Point, tuned: Point, spread: dict, runs=200, seed=1) -> dict:
    """The same two curves under engines that differ in what the fit does not pin down.
    Gains are compared inside each engine, so an error common to both curves cancels out."""
    rng = np.random.default_rng(seed)
    gain, power, over = [], [], {w: [] for w in WATCHED}
    for _ in range(runs):
        p = {k: getattr(eng.p, k) * rng.normal(1, s) for k, s in spread.items()}
        e = eng.with_params(**p)
        a = e.run(stock.rpm, stock.q, stock.boost, stock.rail, stock.soi)
        b = e.run(tuned.rpm, tuned.q, tuned.boost, tuned.rail, tuned.soi)
        gain.append(b.kw.max() / a.kw.max() - 1)
        power.append(b.kw.max())
        for w, v in limits_of(a).excess(b, 1.0).items():
            over[w].append(v.max())
    return {"gain": np.percentile(gain, [5, 50, 95]), "kw": np.percentile(power, [5, 50, 95]),
            "past_hard_limit": {w: float(np.mean(np.array(v) > 0.005)) for w, v in over.items()}}
