"""The linear Kalman filter, as two pure functions on a Gaussian belief `N(mean, cov)`.

    predict:  x = F x + u,   P = F P F' + Q
    update:   S = H P H' + R,   K = P H' S^-1,   x = x + K (z - H x)
              P = (I - K H) P (I - K H)' + K R K'

The covariance uses the Joseph form: it stays symmetric and non-negative under rounding. Sensors at
different rates need no extra code: predict every tick, call `update` when a reading arrives, with
that sensor's `H` and `R`.

Implements: eq:estimation:predict
Implements: eq:estimation:update
Docs: dev/docs/latex/control/estimation.tex.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Gaussian:
    mean: np.ndarray  # (n,)
    cov: np.ndarray  # (n, n)


def predict(
    state: Gaussian, F: np.ndarray, Q: np.ndarray, known_input: np.ndarray | None = None
) -> Gaussian:
    """Move the belief one step: `x = F x + known_input`, `P = F P F' + Q`."""
    mean = F @ state.mean
    if known_input is not None:
        mean = mean + known_input
    return Gaussian(mean, F @ state.cov @ F.T + Q)


def update(state: Gaussian, z: np.ndarray, H: np.ndarray, R: np.ndarray) -> Gaussian:
    """Fold in a reading `z = H x + noise` with noise covariance `R`."""
    P = state.cov
    S = H @ P @ H.T + R
    K = np.linalg.solve(S, H @ P).T  # P H' S^-1, as S and P are symmetric
    mean = state.mean + K @ (z - H @ state.mean)
    I_KH = np.eye(len(mean)) - K @ H
    return Gaussian(mean, I_KH @ P @ I_KH.T + K @ R @ K.T)
