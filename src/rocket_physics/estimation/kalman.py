"""The linear Kalman filter, as two pure functions on a Gaussian belief `N(mean, cov)`.

    predict:  x = F x + u,   P = F P F' + Q
    update:   S = H P H' + R,   K = P H' S^-1,   x = x + K (z - H x)
              P = (I - K H) P (I - K H)' + K R K'

The covariance uses the Joseph form: it stays symmetric and non-negative under rounding. Sensors at
different rates need no extra code: predict every tick, call `update` when a reading arrives, with
that sensor's `H` and `R`.

Implements: eq:estimation:predict
Implements: eq:estimation:update
Implements: eq:estimation:gate
Implements: eq:estimation:ekf-update
Docs: dev/docs/latex/control/estimation.tex.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.stats import chi2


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


@dataclass(frozen=True)
class GatedUpdate:
    """What `gated_update` decided. `correction` is zero and `cov` unchanged when rejected."""

    accepted: bool
    correction: np.ndarray  # (n,) the error-state correction K nu
    cov: np.ndarray  # (n, n) the covariance after the update
    innovation: np.ndarray  # (m,) nu
    innovation_cov: np.ndarray  # (m, m) S
    nis: float  # d^2 = nu' S^-1 nu, the normalised innovation squared
    dof: int  # m, the degrees of freedom of d^2
    threshold: float  # the gate on d^2; infinite when gating is off


def gate_threshold(dof: int, gate_probability: float | None) -> float:
    """The `1 - p` quantile of chi-square with `dof` degrees of freedom; `inf` without a gate."""
    if gate_probability is None or gate_probability <= 0.0:
        return float("inf")
    return float(chi2.isf(gate_probability, dof))


def gated_update(
    cov: np.ndarray,
    innovation: np.ndarray,
    H: np.ndarray,
    R: np.ndarray,
    gate_probability: float | None = 1e-3,
) -> GatedUpdate:
    """One error-state update with a chi-square test on the innovation.

        nu = z - h(x),  S = H P H' + R,  d^2 = nu' S^-1 nu
        reject if d^2 > chi2_dof(1 - gate_probability)
        K = P H' S^-1,  dx = K nu,  P = (I - K H) P (I - K H)' + K R K'

    The caller owns the nominal state: it adds `correction` to it (and resets the covariance for
    the attitude part). A rejected reading leaves everything as it was, so a bad fix costs nothing.
    With `gate_probability=None` every reading is accepted.
    """
    nu = np.atleast_1d(np.asarray(innovation, dtype=float))
    S = H @ cov @ H.T + R
    S_inv_nu = np.linalg.solve(S, nu)
    nis = float(nu @ S_inv_nu)
    dof = len(nu)
    threshold = gate_threshold(dof, gate_probability)
    if nis > threshold:
        return GatedUpdate(False, np.zeros(cov.shape[0]), cov, nu, S, nis, dof, threshold)
    K = np.linalg.solve(S, H @ cov).T  # P H' S^-1, as S and P are symmetric
    I_KH = np.eye(cov.shape[0]) - K @ H
    new_cov = I_KH @ cov @ I_KH.T + K @ R @ K.T
    new_cov = 0.5 * (new_cov + new_cov.T)
    return GatedUpdate(True, K @ nu, new_cov, nu, S, nis, dof, threshold)
