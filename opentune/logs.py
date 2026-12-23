"""Recordings in opendash's long format (ms, parameter, identifier, unit, value)."""
from __future__ import annotations

import csv
import gzip
from collections import defaultdict
from pathlib import Path

import numpy as np


def load(path: str | Path) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """identifier -> (seconds, values). The identifier is stable; the display name is not."""
    path = Path(path)
    opener = gzip.open if path.suffix == ".gz" else open
    raw: dict[str, tuple[list, list]] = defaultdict(lambda: ([], []))
    with opener(path, "rt", encoding="utf-8", errors="replace", newline="") as f:
        for row in csv.reader(f):
            if len(row) != 5:
                continue
            try:
                t, v = float(row[0]) / 1000.0, float(row[4])
            except ValueError:
                continue
            raw[row[2]][0].append(t)
            raw[row[2]][1].append(v)
    return {k: (np.array(t), np.array(v)) for k, (t, v) in raw.items()}


def at(series: tuple[np.ndarray, np.ndarray] | None, t: np.ndarray, gap: float) -> np.ndarray:
    """Linear interpolation at `t`, NaN where the two samples around are more than `gap` s apart."""
    if series is None or len(series[0]) < 2:
        return np.full(len(t), np.nan)
    ts, vs = series
    out = np.interp(t, ts, vs, left=np.nan, right=np.nan)
    i = np.clip(np.searchsorted(ts, t), 1, len(ts) - 1)
    out[(ts[i] - ts[i - 1]) > gap] = np.nan
    return out


def table(path: str | Path, channels: dict[str, list[str]], clock: str, gap: float = 1.5) -> dict[str, np.ndarray]:
    """Every channel on the time base of `clock`. A channel lists identifiers by preference."""
    s = load(path)
    base = next((s[i] for i in channels[clock] if i in s), None)
    if base is None:
        return {}
    t = base[0]
    out = {"t": t}
    for name, ids in channels.items():
        col = np.full(len(t), np.nan)
        for i in ids:
            new = at(s.get(i), t, gap)
            col = np.where(np.isnan(col), new, col)
        out[name] = col
    return out


if __name__ == "__main__":
    import sys
    if len(sys.argv) != 3:
        raise SystemExit("python -m opentune.logs RECORDING.csv[.gz] OUT.npz")
    series = load(sys.argv[1])
    np.savez(sys.argv[2], **{f"{k}|t": t for k, (t, _) in series.items()}, **{f"{k}|v": v for k, (_, v) in series.items()})
