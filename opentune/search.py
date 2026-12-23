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
WATCHED = {"torque": 1, "boost": 1, "rail": 1, "pmax": 1, "egt": 1, "post_turbine": 1, "pre_turbine": 1, "flow": 1, "lam": -1}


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
        return {w: s * (measure(p, w) / self.at(w, p.rpm, effort) - 1) for w, s in WATCHED.items() if w in self.hard}

    def tight(self, effort: float) -> "Limits":
        """The same, with the hard limits brought back to this effort. Not torque: that one is a
        figure somebody chose, not one that the model may have wrong."""
        return Limits(self.rpm, self.base, {w: h if w == "torque" else self.at(w, self.rpm, effort) for w, h in self.hard.items()})

    def used(self, p: Point) -> dict:
        """How much of the room between stock and the hard limit each part uses: 0 at the stock
        maximum, 1 at the limit. Where there is no room, being past the limit counts as 2."""
        out = {}
        for w, s in WATCHED.items():
            if w in self.hard:
                b, h = self.at(w, p.rpm, 0), self.at(w, p.rpm, 1)
                room, over = s * (h - b), s * (measure(p, w) - b)
                out[w] = np.where(room > 1e-6 * abs(h), over / np.maximum(room, 1e-9), np.where(over > 1e-3 * abs(h), 2.0, 0.0))
        return out


def make_limits(rpm, stock: Point, hard: dict, free: dict | None = None, proven: Point | None = None) -> Limits:
    """`hard`: a number or an array per part, as absolute values. Parts judged over the whole
    curve take the stock maximum as base; boost is judged speed by speed. `free` replaces a base.
    `proven`: another factory curve for the same parts; what it reaches counts as stock does."""
    base, top = {}, {}
    for w, sign in WATCHED.items():
        if w not in hard:
            continue
        m = measure(stock, w)
        if proven is not None:
            m = (np.maximum if sign > 0 else np.minimum)(m, measure(proven, w))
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


def wanted(rpm, stock: Point, hp: float, nm: float, launch, plateau: float, peak: float) -> np.ndarray:
    """A full-load torque curve with these two figures and nothing more: up from stock over the
    `launch` speeds, flat to `plateau`, straight down to the power peak, fading after it."""
    rpm = np.asarray(rpm, float)
    top = hp / 1.35962 * 9549.3 / peak
    want = np.interp(rpm, [plateau, peak], [nm, top])
    want = np.where(rpm > peak, top * (1 - 1.6 * (rpm / peak - 1)), want)
    share = np.clip((rpm - launch[0]) / (launch[1] - launch[0]), 0, 1)
    return np.maximum(stock.torque, stock.torque + share * (np.minimum(want, nm) - stock.torque))


def strain(p: Point, limits: Limits):
    """The part that is worst off, plus a little of all the others."""
    used = np.array(list(limits.used(p).values()))
    return used.max(axis=0).clip(0), used.max(axis=0).clip(0) + 0.5 * used.clip(0).mean(axis=0)


def reach(eng: Engine, maps, cands, limits: Limits, rpm, stock: Point, want) -> Point:
    """The least strained way of giving `want` torque at each speed. Where no combination gets
    there inside the hard limits, nearly the most that does: the last 1.5 % is not worth its strain."""
    rpm, want = np.asarray(rpm, float), np.array(want, float)
    boost, ratio, adv = (np.empty(len(rpm)) for _ in range(3))
    for i, (n, c) in enumerate(zip(rpm, cands)):
        worst, cost = strain(c, limits)
        # within a step of fuel of the target; the exact quantity comes afterwards
        most = np.where(worst <= 1.0, c.torque, -np.inf).max()
        if most < want[i] * 0.985:
            want[i] = max(most * 0.985, stock.torque[i])
        ok = (worst <= 1.0) & (c.torque >= min(want[i] * 0.997, most))
        k = int(np.argmin(np.where(ok, cost, np.inf))) if ok.any() else int(np.argmin(worst))
        boost[i], ratio[i], adv[i] = c.boost[k], c.rail[k] / maps.rail(n, c.q[k]), c.soi[k] - maps.soi(n, c.q[k])
    # without corners and never below what was picked, unless that takes a part past its limit
    ease = lambda y: np.maximum(y, np.convolve(np.pad(y, 1, mode="edge"), [0.25, 0.5, 0.25], "valid"))
    picked = boost, ratio, adv
    eased = np.clip(ease(boost - stock.boost) + stock.boost, stock.boost, limits.hard["boost"]), ease(ratio), ease(adv)

    def fuel(i, b, r, d):
        """The least fuel that gives the torque with those settings, and the torque it gives."""
        x = np.linspace(0.97, 1.75, 400) * stock.q[i]
        n = rpm[i]
        p = eng.run(n, x, b, np.minimum(maps.rail(n, x) * r, limits.hard["rail"][i]), maps.soi(n, x) + d)
        inside = strain(p, limits)[0] <= 1.02
        there = inside & (p.torque >= want[i])
        k = int(np.argmax(there)) if there.any() else int(np.argmax(np.where(inside, p.torque, -np.inf)))
        return x[k], p.torque[k] if inside.any() else -np.inf

    q, got = np.empty(len(rpm)), np.empty(len(rpm))
    boost, ratio, adv = (y.copy() for y in eased)
    for i in range(len(rpm)):
        q[i], got[i] = fuel(i, boost[i], ratio[i], adv[i])
        if got[i] < want[i] - 0.5:
            other, more = fuel(i, *(y[i] for y in picked))
            if more > got[i]:
                q[i], got[i], boost[i], ratio[i], adv[i] = other, more, *(y[i] for y in picked)

    # The timing map only has rows at some speeds, so a value between two of them has to come
    # from both: what is returned is what can be written.
    rows = maps.timing_rows
    settle = lambda d: np.interp(rpm, rows, np.interp(rows, rpm, d, left=0, right=0))      # stock outside the curve
    raw, adv = adv, settle(adv)
    solve = lambda d: tuple(np.array(x) for x in zip(*(fuel(i, boost[i], ratio[i], d[i]) for i in range(len(rpm)))))
    q, got = solve(adv)
    for _ in range(8):
        short = np.where(got < want - 0.5)[0]
        trial = raw.copy()
        for i in short:
            trial[max(i - 1, 0):i + 2] += 0.4
        q2, got2 = solve(settle(trial))
        if np.maximum(want - got2, 0).sum() >= np.maximum(want - got, 0).sum() - 0.1:
            break
        raw, adv, q, got = trial, settle(trial), q2, got2
    # with the timing settled, what is still short gets the least boost and rail that make it up
    for i in np.where(got < want - 0.5)[0]:
        for b in np.linspace(boost[i], limits.hard["boost"][i], 9):
            for r in np.unique(np.append(np.linspace(1.0, maps.space.rail.max(), 5), ratio[i])):
                x, t = fuel(i, b, r, adv[i])
                if got[i] < want[i] - 0.5 and t > got[i] + 0.1:
                    q[i], got[i], boost[i], ratio[i] = x, t, b, r
    return eng.run(rpm, q, boost, np.minimum(maps.rail(rpm, q) * ratio, limits.hard["rail"]), maps.soi(rpm, q) + adv)


def squeeze(eng: Engine, maps, cands, limits_of, limits: Limits, rpm, stock: Point, spread: dict, risk=0.05, runs=200):
    """The most that comes out without putting a part at risk: the highest effort at which no
    limit but torque (see `tight`) is passed by more than 3 % in more than `risk` of the engines.
    Returns the curve, its effort and [effort, kW, worst chance] of each one tried."""
    tried, found = [], None
    for e in np.linspace(0.1, 1.0, 10):
        inside = limits.tight(e)
        p = reach(eng, maps, cands, inside, rpm, stock, np.maximum(inside.hard["torque"], stock.torque))
        over = robustness(eng, limits_of, stock, p, spread, runs)["past_hard_limit"]
        chance = max(x for w, x in over.items() if w != "torque")
        tried.append([float(e), float(p.kw.max()), chance])
        if chance <= risk and (found is None or p.kw.mean() > found[0].kw.mean()):
            found = p, float(e)
    return (*(found or (stock, 0.0)), tried)


def holding_back(p: Point, limits: Limits, near=0.93) -> list[str]:
    """At each speed, the parts that use most of their room (or the one that uses most)."""
    used = {w: np.broadcast_to(x, p.rpm.shape) for w, x in limits.used(p).items()}
    out = []
    for i in range(len(p.rpm)):
        full = [w for w, x in used.items() if x[i] >= near]
        out.append(", ".join(full) if full else max(used, key=lambda w: used[w][i]) + " (most used)")
    return out


def meet(eng: Engine, maps, cands, limits: Limits, rpm, stock: Point, hp: float, nm: float, launch, plateau: float):
    """The curve with these two figures, and the torque it was asked. The power peak is put at each
    speed that can give it, the three least strained, and the one that falls least short stays."""
    cost = []
    for n, c in zip(rpm, cands):
        ok = (n >= plateau + 500) & (c.kw * 1.35962 >= hp)
        cost.append(np.where(ok, sum(strain(c, limits)), np.inf).min())
    peaks = [i for i in np.argsort(cost)[:3] if np.isfinite(cost[i])] or [int(np.argmax([c.kw.max() for c in cands]))]
    tried = []
    for i in peaks:
        want = wanted(rpm, stock, hp, nm, launch, plateau, float(rpm[i]))
        p = reach(eng, maps, cands, limits, rpm, stock, want)
        tried.append((max(hp - p.kw.max() * 1.35962, 0) * 10 + np.maximum(want - p.torque, 0).sum(), len(tried), p, want))
    return min(tried)[2:]


def optimum(effort, kw, kw_stock, weight=1.0) -> int:
    """Where one more step of effort costs more than it gives. The gain counts as a share of the
    gain at full effort; the cost is `weight` x effort squared, because wear grows faster than
    load. That square is a judgement, not a measurement: `weight` is there to change it."""
    kw = np.asarray(kw, float)
    return int(np.argmax((kw - kw_stock) / max(kw.max() - kw_stock, 1e-9) - weight * np.asarray(effort, float) ** 2))


def robustness(eng: Engine, limits_of, stock: Point, tuned: Point, spread: dict, runs=200, seed=1) -> dict:
    """The same two curves under engines that differ in what the fit does not pin down.
    Gains are compared inside each engine, so an error common to both curves cancels out.
    Past a limit means more than 3 % past it: a goal sits on its torque limit by design."""
    rng = np.random.default_rng(seed)
    gain, power, over = [], [], {w: [] for w in limits_of(stock, eng).hard}
    for _ in range(runs):
        p = {k: getattr(eng.p, k) * rng.normal(1, s) for k, s in spread.items()}
        e = eng.with_params(**p)
        a = e.run(stock.rpm, stock.q, stock.boost, stock.rail, stock.soi)
        b = e.run(tuned.rpm, tuned.q, tuned.boost, tuned.rail, tuned.soi)
        gain.append(b.kw.max() / a.kw.max() - 1)
        power.append(b.kw.max())
        for w, v in limits_of(a, e).excess(b, 1.0).items():
            over[w].append(v.max())
    return {"gain": np.percentile(gain, [5, 50, 95]), "kw": np.percentile(power, [5, 50, 95]),
            "past_hard_limit": {w: float(np.mean(np.array(v) > 0.03)) for w, v in over.items()}}
