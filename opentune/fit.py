"""Fitting the engine model to one engine: its own torque maps and its own recordings."""
from __future__ import annotations

import numpy as np
from scipy.optimize import least_squares

from .engine import Engine


def volumetric(eng: Engine, rpm, boost, air, full, bins, least=5) -> tuple:
    """Volumetric efficiency by speed: the median in each bin, from boost and measured air.
    `full` marks full load, where the EGR valve is shut and all the charge is fresh air."""
    ok = np.isfinite(rpm + boost + air) & full
    unit = eng.with_params(ve=((1000.0, 1.0), (5000.0, 1.0)))
    ratio = air[ok] / unit.air_mg(rpm[ok], boost[ok])
    out = []
    for a, b in zip(bins[:-1], bins[1:]):
        m = (rpm[ok] >= a) & (rpm[ok] < b)
        if m.sum() >= least:
            out.append(((a + b) / 2, float(np.median(ratio[m]))))
    return tuple(out)


def efficiency(eng: Engine, rpm, q, boost, rail, soi, inner) -> tuple[Engine, np.ndarray]:
    """Wall losses, mixing tail and torque scale, so that the model gives the ECU's own
    fuel-to-torque map at full load. The scale is held near 1: far from it would mean the
    physics is wrong, not the engine."""
    def model(v):
        return eng.with_params(wall=v[0], tail=v[1], torque=v[2])

    def err(v):
        p = model(v).run(rpm, q, boost, rail, soi)
        return np.concatenate([(p.inner / inner - 1) * 100, [(v[0] - 1) / 0.15, (v[1] - 28) / 3, (v[2] - 1) / 0.04]])

    s = least_squares(err, [1.0, 30.0, 1.0], bounds=([0.4, 5, 0.85], [2.2, 80, 1.15]), diff_step=1e-2)
    fitted = model(s.x)
    return fitted, fitted.run(rpm, q, boost, rail, soi).inner / inner - 1


def lagged(t, x, tau):
    """First-order lag with uneven steps; starts settled, restarts after a gap of 10 s."""
    out = np.empty_like(x)
    out[0] = x[0]
    for i in range(1, len(x)):
        dt = t[i] - t[i - 1]
        out[i] = x[i] if dt > 10 else out[i - 1] + (x[i] - out[i - 1]) * (1 - np.exp(-dt / tau))
    return out


def exhaust(eng: Engine, runs: list[dict], sensor: str = "egt"):
    """Heat lost before the sensor, how it changes with speed, and the lag of what the sensor
    reads, over whole recordings, inside physical bounds: a fast part (the tip) and a slow one (the metal around it).
    Each run: t, rpm, q, boost, rail, soi, egt, fresh (or None). `sensor`: egt before the
    turbine, post_turbine after it.
    Returns engine, (fast s, slow s, fast share), model, measured."""
    zero = eng.with_params(exhaust_loss=0.0, exhaust_speed=0.0)
    base = [zero.run(r["rpm"], r["q"], r["boost"], r["rail"], r["soi"], r.get("fresh")) for r in runs]

    def series(v):
        loss, speed, fast, slow, part = v
        out = []
        for r, b in zip(runs, base):
            drop = (loss + speed * (r["rpm"] - 2500) / 1000) * (b.egt + 273.15 - 380.0)
            x = getattr(b, sensor) - drop       # the cycle is run once: its heat does not depend on v
            out.append(part * lagged(r["t"], x, fast) + (1 - part) * lagged(r["t"], x, slow))
        return out

    def err(v):
        out = []
        for r, s in zip(runs, series(v)):
            w = np.interp(r["egt"], [300, 500, 650], [0.1, 0.5, 5.0])   # full load is what the search uses
            settled = r["t"] - r["t"][0] > 20                           # the start of each run is unknown
            out.append(((s - r["egt"]) * w)[settled])
        return np.concatenate(out + [[(v[3] - 25) / 1.0]])

    s = least_squares(err, [0.2, 0.01, 3.0, 25.0, 0.6], loss="soft_l1", f_scale=30, x_scale=[0.1, 0.05, 1, 10, 0.1],
                      bounds=([0.0, 0.0, 0.5, 10.0, 0.2], [0.35, 0.04, 9.0, 60.0, 0.95]))
    return (eng.with_params(exhaust_loss=float(s.x[0]), exhaust_speed=float(s.x[1])), s.x[2:],
            np.concatenate(series(s.x)), np.concatenate([r["egt"] for r in runs]))
