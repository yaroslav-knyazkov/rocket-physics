"""`models/thrust/grain.py` -- inertia of the propellant grain and how its shape changes while it
burns (thrust.tex, "Inertia of the propellant"). Pure functions, not wired into any run: nothing
integrates rotation yet. The whole-surface burner is not coded (thrust.tex gives no equation for
how its two radii change).

The grain is a hollow cylinder (outer radius `r_o`, core radius `r_i`, length `l`) about its own
centre, with the axis `x` along the rocket. Transverse inertia is the same about `y` and `z`.

Docs: dev/docs/latex/models/thrust.tex, "Inertia of the propellant" (no equation label yet).
"""

from __future__ import annotations

import numpy as np

from rocket_physics.errors import ModelError


def hollow_cylinder_inertia(
    mass: np.ndarray | float,
    outer_radius: float,
    inner_radius: np.ndarray | float,
    length: np.ndarray | float,
) -> tuple[np.ndarray | float, np.ndarray | float]:
    """`(I_xx, I_yy)`, with `I_zz = I_yy`:
    `I_xx = m (r_o^2 + r_i^2) / 2`, `I_yy = m [(r_o^2 + r_i^2) / 4 + l^2 / 12]`."""
    radii_squared = outer_radius**2 + inner_radius**2
    i_xx = 0.5 * mass * radii_squared
    i_yy = mass * (radii_squared / 4.0 + length**2 / 12.0)
    return i_xx, i_yy


def core_burner_inner_radius(
    propellant_mass: np.ndarray | float,
    outer_radius: float,
    length: float,
    density: float,
) -> np.ndarray | float:
    """Core burner (constant length): `r_i^2 = r_o^2 - m_prop / (pi rho_p l)`."""
    r_i_squared = outer_radius**2 - propellant_mass / (np.pi * density * length)
    if np.any(r_i_squared < -1e-12 * outer_radius**2):  # allow rounding at a full solid grain
        raise ModelError("core burner: propellant mass is more than fills the cylinder")
    return np.sqrt(np.maximum(r_i_squared, 0.0))


def end_burner_length(
    propellant_mass: np.ndarray | float, outer_radius: float, density: float
) -> np.ndarray | float:
    """End burner (solid, `r_i = 0`): `l = m_prop / (pi rho_p r_o^2)`."""
    return propellant_mass / (np.pi * density * outer_radius**2)
