"""python -m opentune.timing VEHICLE[/goal]: how good the injection timing of each curve is.

At each speed, with fuel, boost and rail held, the start of the main injection is swept. That
gives the timing of best efficiency, how much the curve gives away by not being there, and
what each step towards it costs in cylinder pressure and saves in exhaust heat. Full load only:
at part load there is EGR, and the model has not been checked there."""
from __future__ import annotations

import json
import sys

import numpy as np

from . import vehicles
from .engine import Engine, Point

SWEEP = np.arange(-6.0, 20.5, 0.5)


def sweep(eng: Engine, p: Point, steps=SWEEP) -> Point:
    """Every speed of a curve (columns) at every offset of timing (rows)."""
    return eng.run(p.rpm, p.q, p.boost, p.rail, p.soi + np.asarray(steps)[:, None])


def analyse(eng: Engine, p: Point, near=0.99) -> list[dict]:
    """`knee`: the latest timing that still gives `near` of the best efficiency. From there on,
    advance buys almost nothing and keeps raising the pressure."""
    s = sweep(eng, p)
    rows = []
    for i in range(len(p.rpm)):
        eff = s.efficiency[:, i]
        best, knee = int(np.argmax(eff)), int(np.argmax(eff >= eff.max() * near))
        here = int(np.argmin(abs(SWEEP)))
        slope = lambda y: float((y[here + 2, i] - y[here - 2, i]) / (SWEEP[here + 2] - SWEEP[here - 2]))
        rows.append({"rpm": float(p.rpm[i]), "soi": float(p.soi[i]), "ca50": float(p.ca50[i]), "efficiency": float(eff[here]),
                     "best": float(eff[best]), "best_soi": float(s.soi[best, i]), "knee_soi": float(s.soi[knee, i]),
                     "best_ca50": float(s.ca50[best, i]), "best_at_edge": best in (0, len(SWEEP) - 1),
                     "lost_pct": float((1 - eff[here] / eff[best]) * 100), "pmax": float(p.pmax[i]), "knee_pmax": float(s.pmax[knee, i]),
                     "torque_per_deg": slope(s.torque), "pmax_per_deg": slope(s.pmax), "egt_per_deg": slope(s.egt),
                     "p_comp": float(p.p_comp[i]), "t_comp": float(p.t_comp[i])} | {f"to {k}": float(v[i]) for k, v in p.energy.items()})
    return rows


SHOWN = [("rpm", "rpm", 1, 0), ("soi", "SOI deg", 1, 1), ("ca50", "CA50 deg", 1, 1), ("efficiency", "eff %", 100, 1), ("lost_pct", "lost %", 1, 1),
         ("knee_soi", "SOI 99%", 1, 1), ("best_soi", "SOI best", 1, 1), ("pmax", "pmax bar", 1, 0), ("knee_pmax", "at 99%", 1, 0),
         ("torque_per_deg", "N·m/deg", 1, 1), ("pmax_per_deg", "bar/deg", 1, 1), ("egt_per_deg", "C/deg", 1, 0),
         ("p_comp", "comp bar", 1, 0), ("t_comp", "comp C", 1, 0), ("to walls", "walls %", 100, 0), ("to exhaust", "exh %", 100, 0),
         ("to friction", "fric %", 100, 0), ("to gas exchange", "pump %", 100, 1)]


def table(rows) -> str:
    out = ["  ".join(f"{t:>8}" for _, t, _, _ in SHOWN)]
    return "\n".join(out + ["  ".join(f"{r[k] * f:8.{d}f}" for k, _, f, d in SHOWN) for r in rows])


def chart(path, title, eng, curves: dict, limit: float, speeds) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from .report import COLOURS, INK, SOFT, GRID
    plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": SOFT, "xtick.color": SOFT, "ytick.color": SOFT,
                         "axes.edgecolor": GRID, "axes.grid": True, "grid.color": GRID, "axes.axisbelow": True})
    fig, axes = plt.subplots(2, len(speeds), figsize=(13, 6.8), sharex="col", sharey="row", constrained_layout=True)
    for name, p in curves.items():
        s, colour = sweep(eng, p), COLOURS[name.split(" ")[0]]
        for j, n in enumerate(speeds):
            i = int(np.argmin(abs(p.rpm - n)))
            for ax, y, dot in ((axes[0, j], s.efficiency[:, i] * 100, p.efficiency[i] * 100), (axes[1, j], s.pmax[:, i], p.pmax[i])):
                ax.plot(s.soi[:, i], y, color=colour, lw=2, label=name if j == 0 else None)
                ax.plot(p.soi[i], dot, "o", ms=9, color=colour, mec="white", mew=2, zorder=3)
    for j, n in enumerate(speeds):
        axes[0, j].set_title(f"{n:.0f} rpm", loc="left", fontsize=10, color=INK)
        axes[1, j].axhline(limit, color=SOFT, lw=1.5, ls=(0, (6, 4)), label="Hard limit" if j == 0 else None)
        axes[1, j].set_xlabel("start of injection, deg before TDC")
    axes[0, 0].set_ylabel("brake efficiency, %")
    axes[1, 0].set_ylabel("peak cylinder pressure, bar")
    for ax in axes.flat:
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(length=0)
    fig.legend(*axes[1, 0].get_legend_handles_labels(), loc="outside upper right", ncols=4, frameon=False)
    fig.suptitle(title + "\nWhat timing gives and costs (model). Dot: where the curve is", x=0.01, ha="left", fontsize=12, color=INK)
    fig.savefig(path, dpi=110, facecolor="white")
    plt.close(fig)


def main() -> None:
    name = sys.argv[1]
    work = vehicles.ROOT / "work" / name
    v = vehicles.get(name.split("/")[0])
    eng, _ = v.fit()
    stock = v.curve(eng)
    saved = json.loads((work / "result.json").read_text(encoding="utf-8"))["curves"]
    curves = {k: eng.run(*(np.array(c[x]) for x in ("rpm", "q", "boost", "rail", "soi"))) for k, c in saved.items()}
    out = {}
    for k, p in curves.items():
        out[k] = analyse(eng, p)
        print(f"\n{k}\n{table(out[k])}")
    (work / "timing.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    speeds = [v.rpm[int(np.argmin(abs(v.rpm - n)))] for n in (2000, 2500, 3250, 4000)]
    chart(work / "timing.png", v.name, eng, curves, float(v.limits(stock, eng).hard["pmax"].max()), speeds)


if __name__ == "__main__":
    main()
