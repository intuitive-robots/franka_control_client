"""Simulated tactile array (no hardware): a contact blob that presses and moves.

Same interface as OpenTacSensor, for trying recording / GUI code on any machine.
"""

from __future__ import annotations

import time
from typing import Tuple

import numpy as np

from .tactile_sensor import TactileSensor


class SimTactileSensor(TactileSensor):
    def __init__(
        self,
        name: str,
        shape: Tuple[int, int] = (29, 6),
        hz: float = 100.0,
        baseline: float = 200.0,
        peak: float = 3000.0,
        noise: float = 15.0,
        seed: int = 0,
    ) -> None:
        super().__init__(name, shape)
        self.hz = float(hz)
        self.baseline_counts, self.peak, self.noise = float(baseline), float(peak), float(noise)
        self._rng = np.random.default_rng(seed)
        self._open_flag = False
        self._t0 = time.perf_counter()

    def _open(self) -> None:
        self._open_flag = True

    def _close(self) -> None:
        self._open_flag = False

    def _frames(self):
        rows, cols = self.shape
        rr, cc = np.mgrid[0:rows, 0:cols]
        period = 1.0 / self.hz
        t_next = time.perf_counter()
        while self._open_flag:
            t = time.perf_counter() - self._t0
            press = max(0.0, np.sin(0.8 * t))  # presses half of the time
            r0 = (rows - 1) * (0.5 + 0.35 * np.sin(0.3 * t))
            c0 = (cols - 1) * (0.5 + 0.3 * np.cos(0.5 * t))
            blob = np.exp(-(((rr - r0) / 3.0) ** 2 + ((cc - c0) / 1.5) ** 2))
            img = self.baseline_counts + press * self.peak * blob + self._rng.normal(0.0, self.noise, self.shape)
            yield np.clip(img, 0.0, 4095.0).astype(np.float32), time.time()
            t_next += period
            delay = t_next - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                t_next = time.perf_counter()
