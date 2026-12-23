"""What a run leaves behind: a table, a JSON file and a page of charts."""
from __future__ import annotations

import json

import numpy as np

HP = 1.35962
COLUMNS = [("rpm", "rpm", 0), ("q", "fuel mg", 1), ("lam", "lambda", 2), ("boost", "boost kPa", 0), ("rail", "rail bar", 0),
           ("soi", "SOI deg", 1), ("torque", "N·m", 0), ("hp", "hp", 0), ("bsfc", "g/kWh", 0), ("pmax", "pmax bar", 0),
           ("egt", "T3 C", 0), ("pre_turbine", "p3 kPa", 0)]
COLOURS = {"Stock": "#257de0", "Optimum": "#f47230", "Reference": "#00b894", "Factory": "#8b5cd6"}
INK, SOFT, GRID = "#191919", "#666666", "#e4e4e4"


def value(p, key):
    return p.kw * HP if key == "hp" else getattr(p, key)


def table(p) -> str:
    rows = ["  ".join(f"{t:>9}" for _, t, _ in COLUMNS)]
    for i in range(len(p.rpm)):
        rows.append("  ".join(f"{value(p, k)[i]:9.{d}f}" for k, _, d in COLUMNS))
    return "\n".join(rows)


def to_json(path, curves: dict, extra: dict) -> None:
    data = {name: {k: [round(float(v), 4) for v in value(p, k)] for k, _, _ in COLUMNS} | {"air": [float(a) for a in p.air]}
            for name, p in curves.items()}
    path.write_text(json.dumps({"curves": data} | extra, indent=1, default=float, ensure_ascii=False), encoding="utf-8")


def charts(path, title: str, curves: dict, limits, effort, kw, kw_stock, chosen: int, reference=None) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "sans-serif", "font.size": 9, "text.color": INK, "axes.labelcolor": SOFT,
                         "xtick.color": SOFT, "ytick.color": SOFT, "axes.edgecolor": GRID, "axes.grid": True,
                         "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True})
    fig, axes = plt.subplots(3, 3, figsize=(13, 10), constrained_layout=True)
    panels = [("torque", "Torque at the crankshaft, N·m"), ("hp", "Power, hp"), ("q", "Fuel, mg per stroke"),
              ("boost", "Boost, kPa absolute"), ("egt", "Exhaust before the turbine, °C (model)"), ("pmax", "Peak cylinder pressure, bar (model)"),
              ("pre_turbine", "Pressure before the turbine, kPa (model)"), ("lam", "Lambda")]
    for ax, (key, name) in zip(axes.flat, panels):
        for label, p in curves.items():
            ax.plot(p.rpm, value(p, key), color=COLOURS[label.split(" ")[0]], lw=2, solid_capstyle="round", solid_joinstyle="round", label=label)
        if key in limits.hard:
            h = limits.hard[key]
            ax.plot(limits.rpm, h, color=SOFT, lw=1.5, ls=(0, (6, 4)), label="Hard limit", zorder=1.5)
        ax.set_title(name, loc="left", fontsize=10, color=INK)
        ax.set_xlabel("rpm")
    ax = axes.flat[8]
    if chosen < 0:                                          # a goal: how much of its room each part uses
        names = list(limits.hard)
        most = [min(max(float(limits.used(curves["Optimum"])[w].max()), 0), 1) for w in names]
        ax.barh(names[::-1], most[::-1], height=0.5, color=COLOURS["Optimum"])
        ax.set_xlim(0, 1)
        ax.set_title("Room used, from factory loads to the hard limit", loc="left", fontsize=10, color=INK)
        ax.set_xlabel("0: loads the factory already allows; 1: hard limit")
        return _finish(fig, axes, plt, path, title)
    ax.plot(effort, np.array(kw) * HP, color=COLOURS["Optimum"], lw=2)
    ax.plot(effort[chosen], kw[chosen] * HP, "o", ms=8, color=COLOURS["Optimum"], mec="white", mew=2)
    ax.axhline(kw_stock * HP, color=COLOURS["Stock"], lw=2)
    ax.annotate("Optimum", (effort[chosen], kw[chosen] * HP), xytext=(8, -14), textcoords="offset points", color=INK)
    ax.annotate("Stock", (0.98, kw_stock * HP), xytext=(0, 5), textcoords="offset points", ha="right", color=INK)
    ax.set_title("Peak power, hp, against effort", loc="left", fontsize=10, color=INK)
    ax.set_xlabel("effort (0: loads the factory already allows; 1: hard limits)")
    _finish(fig, axes, plt, path, title)


def _finish(fig, axes, plt, path, title) -> None:
    for ax in axes.flat:
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(length=0)
    handles, labels = axes.flat[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="outside upper right", ncols=len(labels), frameon=False)
    fig.suptitle(title, x=0.01, ha="left", fontsize=13, color=INK)
    fig.savefig(path, dpi=110, facecolor="white")
    plt.close(fig)
