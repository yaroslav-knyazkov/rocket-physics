"""`dynamics/forces.py` -- L2: force assembly from model outputs (§7).

M1's RHS (`rhs_point.py`, §5.4.1) needs exactly the net axial force `T - D`: thrust and drag act
*exactly* along the velocity vector by construction, so there is no normal/lift component for
this module to assemble for M1. `drag_force` is the standard aerodynamic-drag magnitude; since
`aerodynamics.tex:137`'s wiring (`simulations/flight.py::_aero_drag_from_models`), it is called
on every `run_flight_from_scenario` run, fed by whichever `AeroModel`/`AtmosphereModel` the
scenario resolves (`models/aerodynamics/linearized.py`, `tabulated.py`), with its result passed
into `net_axial_force` as the `drag` term.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.dynamics.axis import unit

# Vector forces, shape `(N, 3)` in the integration axes. They take what they need (mass, `g`,
# `v_rel`, the axis) and know nothing about the Earth or where `v_rel` came from.


def thrust_force(magnitude: np.ndarray, axis: np.ndarray) -> np.ndarray:
    """`T = T_mag * x_t`."""
    return np.asarray(magnitude)[..., np.newaxis] * axis


def drag_vector(magnitude: np.ndarray, v_rel: np.ndarray) -> np.ndarray:
    """`-D * unit(v_rel)`: opposes the motion through the air, zero when there is none."""
    return -np.asarray(magnitude)[..., np.newaxis] * unit(v_rel, np.zeros(3))


def weight(mass: np.ndarray, g: np.ndarray) -> np.ndarray:
    """`m g`."""
    return np.asarray(mass)[..., np.newaxis] * g


def net_axial_force(thrust: np.ndarray, drag: np.ndarray) -> np.ndarray:
    """`T - D`, along the velocity vector (§5.4.1) -- M1's only axial force; no normal/lift term
    exists in this model (angle of attack identically zero)."""
    return np.asarray(thrust) - np.asarray(drag)


def drag_force(
    *,
    density: np.ndarray,
    speed: np.ndarray,
    reference_area: float,
    drag_coefficient: np.ndarray,
) -> np.ndarray:
    """`0.5 * rho * V^2 * A_ref * Cd` -- the standard aerodynamic-drag magnitude. Called by
    `simulations/flight.py::_aero_drag_from_models` for every `run_flight_from_scenario` run
    (`aerodynamics.tex:137`), fed by the resolved `AtmosphereModel`'s density and the resolved
    `AeroModel`'s `Cd`."""
    return (
        0.5
        * np.asarray(density)
        * np.asarray(speed) ** 2
        * reference_area
        * np.asarray(drag_coefficient)
    )
