"""Robot-like noise for a simulated wrist wrench (6,) [F N, T N m], fitted to the FR3's O_F_ext_hat_K in free motion
(157 approach phases of the PCIe HIL recordings, 2026-11-26, after subtracting each episode's first sample):
white noise per 50 Hz sample, and a linear drift per episode (the estimate's pose-dependent offset while the arm moves).
"""
from __future__ import annotations

import numpy as np

WHITE = np.array([0.26, 0.16, 0.32, 0.08, 0.24, 0.07])        # std per sample
DRIFT = np.array([0.29, 0.28, 0.23, 0.26, 0.21, 0.11])        # std of the drift rate, per s


def drift_rate(rng: np.random.Generator) -> np.ndarray:
    """An episode's drift rate (6,), per s."""
    return rng.normal(0.0, DRIFT)


def add(wrench: np.ndarray, t: np.ndarray, rate: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """wrench (..., 6) at times t (...) in s since the episode start, with the episode's drift rate."""
    return wrench + np.asarray(t)[..., None] * rate + rng.normal(0.0, WHITE, np.shape(wrench))
