"""python -m opentune VEHICLE [--judge IMAGE] [--effort E] [--weight W] [--runs N] [--no-write]"""
from __future__ import annotations

import argparse

import numpy as np

from . import report, search, vehicles
from .ecu import Image


def main() -> None:
    a = argparse.ArgumentParser(prog="opentune", description=__doc__)
    a.add_argument("vehicle", choices=["cayenne", "astra"])
    a.add_argument("--judge", metavar="IMAGE", help="another tune of the same program, measured with the same ruler")
    a.add_argument("--effort", type=float, help="0..1: skip the optimum and take this effort")
    a.add_argument("--weight", type=float, default=1.0, help="cost of effort in the optimum (default 1)")
    a.add_argument("--runs", type=int, default=200, help="engines tried in the robustness check")
    a.add_argument("--no-write", action="store_true", help="no candidate image")
    o = a.parse_args()

    v = vehicles.get(o.vehicle)
    out = vehicles.ROOT / "work" / o.vehicle
    out.mkdir(parents=True, exist_ok=True)
    print(v.name)
    eng, quality = v.fit()
    print("fit:", quality)
    stock = v.curve(eng)
    limits = v.limits(stock)
    cands = search.candidates(eng, v, v.rpm, stock, limits, v.space)
    effort = np.linspace(0, 1, 21)
    curves = [search.curve(eng, v, cands, limits, v.rpm, stock, e) for e in effort]
    mean, peak = ([f(c.kw) for c in curves] for f in (np.mean, np.max))
    k = search.optimum(effort, mean, stock.kw.mean(), o.weight) if o.effort is None else int(np.argmin(abs(effort - o.effort)))
    best = curves[k]
    print(f"{sum(len(c.q) for c in cands)} combinations; effort {effort[k]:.2f}")
    shown = {"Stock": stock, "Optimum": best}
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
          + "chance past a hard limit: " + str({w: round(x, 2) for w, x in sure["past_hard_limit"].items() if x}))
    written = []
    if not o.no_write:
        image = Image(v.image.path, v.a2l)
        written = v.write(image, stock, best)
        image.save(out / "candidate.bin")
        print("\ncandidate.bin (a candidate to study, not a file to flash):")
        for name, n in written:
            print(f"  {name}: {n}")
    report.to_json(out / "result.json", shown, {"fit": quality, "effort": effort[k], "robustness": {
        "gain": list(sure["gain"]), "past_hard_limit": sure["past_hard_limit"]}, "written": written,
        "path": [[float(e), float(p)] for e, p in zip(effort, peak)]})
    report.charts(out / "report.png", v.name, shown, limits, effort, peak, stock.kw.max(), k)


if __name__ == "__main__":
    main()
