"""What the sensors sense. Vectors are `(..., 3)`; gravity `g` is the vector, Down positive in NED.

Implements: eq:sensors:specific-force
Implements: eq:sensors:imu-truth
Implements: eq:sensors:mag
Docs: dev/docs/latex/models/sensors.tex.
"""

from __future__ import annotations

import numpy as np


def specific_force(acceleration: np.ndarray, g: np.ndarray) -> np.ndarray:
    """`f = a - g`: what an accelerometer feels. At rest it is `-g` (it reads +g0 upward), in free
    fall it is 0."""
    return np.asarray(acceleration, dtype=float) - np.asarray(g, dtype=float)


def lever_arm_acceleration(omega: np.ndarray, alpha: np.ndarray, arm: np.ndarray) -> np.ndarray:
    """Extra acceleration of a point `arm` (body, CG -> point) on a rotating body:
    `alpha x arm + omega x (omega x arm)` (Euler + centripetal), all in body axes."""
    omega, alpha, arm = (np.asarray(v, dtype=float) for v in (omega, alpha, arm))
    return np.cross(alpha, arm) + np.cross(omega, np.cross(omega, arm))


def specific_force_body(
    body_to_ned: np.ndarray,
    acceleration: np.ndarray,
    g: np.ndarray,
    omega: np.ndarray,
    alpha: np.ndarray,
    arm: np.ndarray,
) -> np.ndarray:
    """What an accelerometer at `arm` from the CG feels, in body axes:
    `R^T (a - g) + alpha x arm + omega x (omega x arm)`, with `a` the CG acceleration in NED."""
    f_ned = specific_force(acceleration, g)
    f_body = np.einsum("...ji,...j->...i", np.asarray(body_to_ned, dtype=float), f_ned)
    return f_body + lever_arm_acceleration(omega, alpha, arm)


def field_ned(total: float, inclination_deg: float, declination_deg: float) -> np.ndarray:
    """The Earth field in NED, `B (cos I cos D, cos I sin D, sin I)`, in the unit of `total`."""
    inc, dec = np.radians(inclination_deg), np.radians(declination_deg)
    return total * np.array([np.cos(inc) * np.cos(dec), np.cos(inc) * np.sin(dec), np.sin(inc)])


def field_in_body(body_to_ned: np.ndarray, field: np.ndarray) -> np.ndarray:
    """`R^T m_ned`: the field in body axes."""
    return np.einsum("...ji,...j->...i", np.asarray(body_to_ned, dtype=float), field)


def quantise(value: np.ndarray, resolution: float) -> np.ndarray:
    """Round to a multiple of `resolution` (0: no rounding)."""
    return resolution * np.round(value / resolution) if resolution > 0.0 else value


def saturate(
    value: np.ndarray, low: float | None, high: float | None
) -> tuple[np.ndarray, np.ndarray]:
    """Clip to `[low, high]` (None: open end); also say which entries were clipped."""
    clipped = np.clip(value, low, high)
    return clipped, clipped != value


def axial(vector: np.ndarray, axis: np.ndarray) -> np.ndarray:
    """The component of `vector` along the unit `axis`: `vector . axis`."""
    return np.sum(np.asarray(vector, dtype=float) * np.asarray(axis, dtype=float), axis=-1)
