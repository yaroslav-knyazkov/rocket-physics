"""`dynamics/parachute.py` -- L2: the drag of an open canopy, simplified (parachute.tex).

Implements: eq:parachute:drag
Implements: eq:parachute:descent-speed

The canopy is not a body of its own: it adds `-1/2 rho (C_D S) |v_rel| v_rel` to the force on the
rocket, with `v_rel` the velocity against the moving air, so wind carries the pair. Opening is
instant (no inflation, no shock load).
"""

from __future__ import annotations

import numpy as np

from rocket_physics.dynamics.axis import norm


def chute_drag_vector(density: np.ndarray, v_rel: np.ndarray, cd_area: np.ndarray) -> np.ndarray:
    """`-1/2 rho C_D S |v_rel| v_rel`, `(N, 3)`; `cd_area` is `(N,)`, zero for a closed canopy."""
    scale = 0.5 * np.asarray(density) * np.asarray(cd_area) * norm(v_rel)
    return -scale[..., np.newaxis] * v_rel


def descent_speed(mass: float, g: float, density: float, cd_area: float) -> float:
    """Steady descent speed, where the canopy drag balances the weight:
    `sqrt(2 m g / (rho C_D S))`."""
    return float(np.sqrt(2.0 * mass * g / (density * cd_area)))


def stiffness_rate(
    density: np.ndarray, cd_area: np.ndarray, speed: np.ndarray, mass: np.ndarray
) -> np.ndarray:
    """`rho C_D S V / m` (1/s): how fast the canopy drag pulls the speed to the descent speed,
    the derivative of `D/m` with respect to `V`. An explicit step of length `dt` is only stable
    while `rate * dt` is small, so the caller sets `dt` from this."""
    return np.asarray(density) * np.asarray(cd_area) * np.asarray(speed) / np.asarray(mass)
