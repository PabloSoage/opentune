"""What the injectors really deliver. The ECU turns a quantity into an opening time with a map.
A tune can stretch that map: more fuel comes out while the ECU goes on counting the same."""
from __future__ import annotations

import numpy as np

from .ecu import Table


class Injector:
    """The factory's map taken as the truth about the injector: opening by pressure and mm3."""

    def __init__(self, factory: Table, per_bar: float, density: float):
        self.factory, self.per_bar, self.density = factory, per_bar, density

    def opening(self, bar, mm3):
        """Goes on in a straight line past the end of the map."""
        t, p = self.factory, np.asarray(bar, float) * self.per_bar
        end = t.y[-1]
        slope = (t(p, end) - t(p, t.y[-2])) / (end - t.y[-2])
        return t(p, mm3) + slope * np.maximum(np.asarray(mm3, float) - end, 0)

    def delivered(self, used: Table, q, bar):
        """Fuel, mg, when an ECU with the map `used` asks for `q`, mg."""
        q, bar = np.broadcast_arrays(np.asarray(q, float), np.asarray(bar, float))
        time = used(bar * self.per_bar, q / self.density)
        steps = np.linspace(0, 1.3 * self.factory.y[-1], 1301)
        out = [np.interp(t, np.maximum.accumulate(self.opening(b, steps)), steps) for t, b in zip(time.ravel(), bar.ravel())]
        same = np.isclose(time, self.factory(bar * self.per_bar, q / self.density), rtol=1e-3)
        return np.where(same, q, np.reshape(out, q.shape) * self.density)
