"""python -m opentune VEHICLE [--target HP NM | --match IMAGE | --squeeze] [--judge IMAGE] [--effort E] [--weight W] [--runs N] [--no-write]

Without a goal: the optimum of power against strain. With one: the least strained way to it.
--squeeze: the most that keeps every part inside its hard limit in 95 % of the engines tried (torque: at its limit)."""
from __future__ import annotations

import argparse

import numpy as np

from . import report, search, vehicles
from .ecu import Image


def main() -> None:
    a = argparse.ArgumentParser(prog="opentune", description=__doc__)
    a.add_argument("vehicle", choices=["cayenne", "astra"])
    a.add_argument("--judge", metavar="IMAGE", help="another tune of the same program, measured with the same ruler")
    a.add_argument("--target", nargs=2, type=float, metavar=("HP", "NM"), help="reach these figures with the least strain")
    a.add_argument("--match", metavar="IMAGE", help="reach the torque of another tune at every speed with the least strain")
    a.add_argument("--squeeze", action="store_true", help="the most without putting a part at risk")
    a.add_argument("--effort", type=float, help="0..1: skip the optimum and take this effort")
    a.add_argument("--weight", type=float, default=1.0, help="cost of effort in the optimum (default 1)")
    a.add_argument("--runs", type=int, default=200, help="engines tried in the robustness check")
    a.add_argument("--no-write", action="store_true", help="no candidate image")
    o = a.parse_args()

    v = vehicles.get(o.vehicle)
    out = vehicles.ROOT / "work" / o.vehicle / ("goal" if o.target or o.match else "squeeze" if o.squeeze else "")
    out.mkdir(parents=True, exist_ok=True)
    print(v.name)
    eng, quality = v.fit()
    print("fit:", quality)
    stock = v.curve(eng)
    limits = v.limits(stock, eng)
    cands = search.candidates(eng, v, v.rpm, stock, limits, v.space)
    effort = np.linspace(0, 1, 21)
    curves = [search.curve(eng, v, cands, limits, v.rpm, stock, e) for e in effort]
    mean, peak = ([f(c.kw) for c in curves] for f in (np.mean, np.max))
    goal = None
    if o.match:
        v.use(Image(o.match, v.a2l))
        goal = np.maximum(v.curve(eng).torque, stock.torque)
        v.use(v.image)
        o.judge = o.judge or o.match
    elif o.target:
        top = search.best_peak(cands, limits, v.rpm, o.target[0], v.plateau + 500)
        goal = search.wanted(v.rpm, stock, *o.target, v.launch, v.plateau, top)
    k = search.optimum(effort, mean, stock.kw.mean(), o.weight) if o.effort is None else int(np.argmin(abs(effort - o.effort)))
    best = curves[k]
    print(f"{sum(len(c.q) for c in cands)} combinations; " + ("least strain for a goal" if goal is not None else "squeeze" if o.squeeze else f"effort {effort[k]:.2f}"))
    if goal is not None:
        best = search.reach(eng, v, cands, limits, v.rpm, stock, goal)
        print("short of the goal by, N·m:", {int(n): round(float(x)) for n, x in zip(v.rpm, goal - best.torque) if x > 1.5} or "nowhere")
    if o.squeeze:
        best, level, tried = search.squeeze(eng, v, cands, v.limits, limits, v.rpm, stock, v.spread)
        print(f"effort {level:.1f}; tried [effort, hp, worst chance of passing a limit]:", [[round(e, 1), round(p * report.HP), round(c, 2)] for e, p, c in tried])
        print("held back by:", dict(zip(map(int, v.rpm), search.holding_back(best, limits.tight(level)))))
    used = {w: round(float(x.max()), 2) for w, x in limits.used(best).items()}
    print("room used between stock (0) and the hard limits (1):", used)
    shown = {"Stock": stock, "Optimum": best}
    if hasattr(v, "sibling"):
        shown["Factory 125 hp"] = v.sibling(eng)
    if o.judge:
        v.use(Image(o.judge, v.a2l))
        shown["Reference tune"] = v.curve(eng)
        v.use(v.image)
    for name, p in shown.items():
        over = {w: round(float(x.max()) * 100, 1) for w, x in limits.excess(p, 1).items() if x.max() > 0.005}
        print(f"\n{name}: {p.kw.max() * report.HP:.0f} hp, {p.torque.max():.0f} N·m"
              + (f"; past the hard limits by (%): {over}" if over else "; inside every hard limit"))
        print(report.table(p))
    sure = search.robustness(eng, v.limits, stock, best, v.spread, o.runs)
    print("\nrobustness: peak gain %.0f / %.0f / %.0f %% (5th, median, 95th); " % tuple(sure["gain"] * 100)
          + "chance of more than 3 % past a hard limit: " + str({w: round(x, 2) for w, x in sure["past_hard_limit"].items() if x}))
    written = []
    if not o.no_write:
        image = Image(v.image.path, v.a2l)
        written = v.write(image, stock, best)
        image.save(out / "candidate.bin")
        print("\ncandidate.bin (a candidate to study, not a file to flash):")
        for name, n in written:
            print(f"  {name}: {n}")
    report.to_json(out / "result.json", shown, {"fit": quality, "effort": level if o.squeeze else effort[k], "robustness": {
        "gain": list(sure["gain"]), "past_hard_limit": sure["past_hard_limit"]}, "written": written,
        "path": [[float(e), float(p)] for e, p in zip(effort, peak)]})
    report.charts(out / "report.png", v.name, shown, limits, effort, peak, stock.kw.max(), k if goal is None and not o.squeeze else -1)


if __name__ == "__main__":
    main()
