"""`dynamics/axis.py` -- L2: where the rocket axis `x_r` points, one small function per model
(architecture-eci-frames §6.3, §6.4). Vectors are `(N, 3)`.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.types.frames import REST_SPEED_EPS


def norm(vector: np.ndarray) -> np.ndarray:
    """`|vector|` over the last axis (faster than `np.linalg.norm` on the small arrays here)."""
    return np.sqrt(np.einsum("...i,...i->...", vector, vector))


def cross(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """`a x b` over the last axis (3), same numbers as `np.cross`, which spends most of its time in
    Python wrappers on arrays this small."""
    out = np.empty(np.broadcast_shapes(a.shape, b.shape))
    out[..., 0] = a[..., 1] * b[..., 2] - a[..., 2] * b[..., 1]
    out[..., 1] = a[..., 2] * b[..., 0] - a[..., 0] * b[..., 2]
    out[..., 2] = a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]
    return out


def direction(vector: np.ndarray, length: np.ndarray) -> np.ndarray:
    """`vector / length`, or zero where `length` is below `REST_SPEED_EPS` (no direction)."""
    divisor = np.where(length < REST_SPEED_EPS, np.inf, length)
    return vector / divisor[..., np.newaxis]


def point_mass_axis(v_hat: np.ndarray, rail_direction: np.ndarray) -> np.ndarray:
    """The point mass points into the relative wind: `x_r = v_hat`, the unit relative velocity.
    At rest relative to the air (`v_hat` is zero) it points along the rail."""
    at_rest = ~v_hat.any(axis=-1, keepdims=True)
    return np.where(at_rest, rail_direction, v_hat)
