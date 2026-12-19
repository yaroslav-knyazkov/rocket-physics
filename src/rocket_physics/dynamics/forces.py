"""`dynamics/forces.py` -- L2: the forces of the point mass, from model outputs (§7).

Vector forces take what they need (mass, `g`, `v_rel`, the axis) and know nothing about the
Earth or where `v_rel` came from. `drag_force` is the drag magnitude from the resolved
atmosphere and aerodynamics models (`simulations/scenario_models.py`).
"""

from __future__ import annotations

import numpy as np

# Vector forces have shape `(N, 3)`, in the integration axes.


def thrust_force(magnitude: np.ndarray, axis: np.ndarray) -> np.ndarray:
    """`T = T_mag * x_t`."""
    return np.asarray(magnitude)[..., np.newaxis] * axis


def drag_vector(magnitude: np.ndarray, v_hat: np.ndarray) -> np.ndarray:
    """`-D * v_hat`, with `v_hat` the unit relative velocity: opposes the motion through the air,
    zero when there is none (`v_hat` is zero then)."""
    return -np.asarray(magnitude)[..., np.newaxis] * v_hat


def weight(mass: np.ndarray, g: np.ndarray) -> np.ndarray:
    """`m g`."""
    return np.asarray(mass)[..., np.newaxis] * g


def drag_force(
    *,
    density: np.ndarray,
    speed: np.ndarray,
    reference_area: float,
    drag_coefficient: np.ndarray,
) -> np.ndarray:
    """`0.5 * rho * V^2 * A_ref * Cd`, the drag magnitude."""
    return (
        0.5
        * np.asarray(density)
        * np.asarray(speed) ** 2
        * reference_area
        * np.asarray(drag_coefficient)
    )
