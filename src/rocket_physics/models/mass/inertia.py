"""`models/mass/inertia.py` -- moment of inertia of the rocket as the propellant burns
(mass.tex, "Moment of inertia"). Pure functions, not wired into any run: nothing integrates
rotation yet (the point-mass flight has no torque equation), so these are for analysis and for the
later rotational models.

The rocket is two parts, the inert part (airframe and casing) and the propellant. Each has its own
inertia about its own centre; moving both to the common centre of mass (parallel-axis theorem)
leaves one extra term with the reduced mass `mu = m_s m_prop / (m_s + m_prop)`. The centre of
mass itself is not needed. Stations are measured aft of the nose tip, as in the centre-of-mass
model, and may be arrays over time (a moving propellant station is allowed).

Docs: dev/docs/latex/models/mass.tex, "Moment of inertia".
"""

from __future__ import annotations

import numpy as np


def reduced_mass(inert_mass: float, propellant_mass: np.ndarray | float) -> np.ndarray | float:
    """`mu = m_s m_prop / (m_s + m_prop)`; zero when the propellant is gone (or no mass at all)."""
    total = inert_mass + propellant_mass
    safe_total = np.where(total > 0.0, total, 1.0)
    return np.where(total > 0.0, inert_mass * propellant_mass / safe_total, 0.0)


def pitch_inertia(
    inert_mass: float,
    propellant_mass: np.ndarray | float,
    inert_inertia: float,
    propellant_inertia: np.ndarray | float,
    inert_station: float,
    propellant_station: np.ndarray | float,
) -> np.ndarray | float:
    """`I_yy = I_yy,s + I_yy,prop + mu (x_prop - x_s)^2`, about the common centre of mass.
    The same value serves yaw when both parts lie on the body axis and are symmetric.

    Implements: eq:mass:inertia-yy
    """
    mu = reduced_mass(inert_mass, propellant_mass)
    return inert_inertia + propellant_inertia + mu * (propellant_station - inert_station) ** 2


def diagonal_tensor(i_xx: float, i_yy: float, i_zz: float) -> np.ndarray:
    """Inertia tensor of a part whose body axes are principal axes."""
    return np.diag([i_xx, i_yy, i_zz])


def inertia_tensor(
    inert_mass: float,
    propellant_mass: np.ndarray | float,
    inert_tensor: np.ndarray,
    propellant_tensor: np.ndarray,
    offset: np.ndarray,
) -> np.ndarray:
    """`I = I_s + I_prop + mu (|d|^2 1 - d d^T)`, `d` the vector from the inert part's centre of
    mass to the propellant's. Shapes: `propellant_mass` `()` or `(K,)`; the two part tensors
    `(3, 3)` or `(K, 3, 3)`; `offset` `(3,)` or `(K, 3)`. Result `(3, 3)` or `(K, 3, 3)`.

    Implements: eq:mass:inertia-tensor
    """
    d = np.asarray(offset, dtype=float)
    mu = np.asarray(reduced_mass(inert_mass, propellant_mass), dtype=float)
    d_squared = np.sum(d * d, axis=-1)
    outer = d[..., :, None] * d[..., None, :]
    shift = d_squared[..., None, None] * np.eye(3) - outer
    return inert_tensor + propellant_tensor + mu[..., None, None] * shift
