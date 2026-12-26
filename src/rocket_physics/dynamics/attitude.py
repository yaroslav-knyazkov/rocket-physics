"""`dynamics/attitude.py` -- L2: the rocket-to-ground(NED) attitude rotation, `R(q)`
(architecture-stage3-ned.md §5).

`flight.tex`'s `eq:flight:m3` already fixes two things this module does not re-open: `R(q)`
takes a rocket-frame vector's components and returns that same physical vector's components in
the ground (NED) frame (`v_ground = R(q) @ v_rocket`), and the attitude state is a quaternion
(Hamilton product, `dq/dt = (1/2) q (x) (0, omega)`), not Euler angles -- chosen specifically to
avoid the near-vertical-ascent gimbal-lock singularity Euler angles would hit.

What this module resolves is the formula and the component-order convention: `q = (q0, q1, q2,
q3)`, **scalar-first**, `q0` the scalar part -- the project's own convention (`flight.tex`'s
kinematics, `conventions.tex`'s notation rules), NOT `scipy.spatial.transform.Rotation`'s own
scalar-last `[x, y, z, w]` order.

Per `decision_required #5` (final decision: Option B), `R(q)` is built by wrapping
`scipy.spatial.transform.Rotation` rather than hand-rolling the Hamilton-quaternion-to-DCM
formula: zero new rotation math to verify, scipy's own test suite backs it. The price is a
silent scalar-first <-> scalar-last reindex, which this module confines to exactly one place
(`rotation_matrix`, see its docstring; `quat_from_matrix` undoes it in one line of its own) and
documents explicitly so no call site has to guess at it. `rotation_matrix`'s own unit tests check
the §5.4 formula's hand-computed numeric values independently of scipy (not just scipy's
self-consistency) precisely to catch a wrong reindex, per the architecture spec's explicit
non-circularity requirement.

Scope, as directed: one small, isolated, pure utility that constructs/applies `R(q)` -- not
wiring it into a planar or 6-DOF dynamics (only the point-mass dynamics exists; the attitude-
rotation *primitive* itself moves out of `\\restodo`).
"""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from rocket_physics.dynamics.axis import cross


def rotation_matrix(q: np.ndarray) -> np.ndarray:
    """q: `(..., 4)` scalar-first unit quaternion `(q0, q1, q2, q3)`, `q0` the scalar part -- the
    project convention (`flight.tex` kinematics, `conventions.tex` notation), NOT scipy's own
    `[x, y, z, w]` scalar-last order. Returns `R(q)`: `(..., 3, 3)`, the rocket-to-ground(NED)
    direction cosine matrix (`eq:flight:m3`), s.t. `v_ground = R(q) @ v_rocket`.

    Internally: renormalizes `q` (`flight.tex` warns the unit-norm constraint is not preserved
    numerically by the integrator) and writes the standard quaternion-to-matrix formula out in
    plain numpy: the flight asks for `R(q)` at every right-hand-side call, and scipy's
    `Rotation` object costs several times as much on arrays this small. The tests compare it
    with `Rotation.from_quat` (`rotation_matrix_scipy`), so the scalar-first order stays checked.
    """
    q = np.asarray(q, dtype=float)
    q = q / np.sqrt(np.sum(q * q, axis=-1, keepdims=True))
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    xx, yy, zz, ww = x * x, y * y, z * z, w * w  # diagonal as scipy: ww + xx - yy - zz, exact zeros
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    matrix = np.empty(q.shape[:-1] + (3, 3))  # filled in place: np.stack is slower on this size
    matrix[..., 0, 0] = ww + xx - yy - zz
    matrix[..., 0, 1] = 2.0 * (xy - wz)
    matrix[..., 0, 2] = 2.0 * (xz + wy)
    matrix[..., 1, 0] = 2.0 * (xy + wz)
    matrix[..., 1, 1] = ww - xx + yy - zz
    matrix[..., 1, 2] = 2.0 * (yz - wx)
    matrix[..., 2, 0] = 2.0 * (xz - wy)
    matrix[..., 2, 1] = 2.0 * (yz + wx)
    matrix[..., 2, 2] = ww - xx - yy + zz
    return matrix


def rotation_matrix_scipy(q: np.ndarray) -> np.ndarray:
    """`rotation_matrix` through `scipy.spatial.transform.Rotation`, the slower reference the
    tests compare it with. The one place the scalar-first -> scalar-last reindex
    (`[q1, q2, q3, q0]`) happens."""
    q = np.asarray(q, dtype=float)
    q_flat = q.reshape(-1, 4)
    q_flat = q_flat / np.linalg.norm(q_flat, axis=-1, keepdims=True)
    matrices = Rotation.from_quat(q_flat[:, [1, 2, 3, 0]]).as_matrix()
    return matrices.reshape(*q.shape[:-1], 3, 3)


def quat_multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product `a (x) b` of scalar-first quaternions, `(..., 4)` each (broadcasting).
    Rotation matrices multiply the same way: `R(a (x) b) = R(a) R(b)`."""
    a, b = np.broadcast_arrays(np.asarray(a, dtype=float), np.asarray(b, dtype=float))
    a_vector, b_vector = a[..., 1:], b[..., 1:]
    scalar = a[..., :1] * b[..., :1] - np.sum(a_vector * b_vector, axis=-1, keepdims=True)
    vector = a[..., :1] * b_vector + b[..., :1] * a_vector + np.cross(a_vector, b_vector)
    return np.concatenate([scalar, vector], axis=-1)


def quat_exp(rotation_vector: np.ndarray) -> np.ndarray:
    """The unit quaternion of a rotation by the vector `phi` (axis `phi/|phi|`, angle `|phi|`):
    `(cos(|phi|/2), sin(|phi|/2) phi/|phi|)`, `(..., 3) -> (..., 4)`. Exact at `phi = 0`."""
    phi = np.asarray(rotation_vector, dtype=float)
    angle = np.linalg.norm(phi, axis=-1, keepdims=True)
    vector_gain = 0.5 * np.sinc(angle / (2.0 * np.pi))  # sin(angle/2) / angle, finite at 0
    return np.concatenate([np.cos(0.5 * angle), vector_gain * phi], axis=-1)


def quat_from_matrix(matrix: np.ndarray) -> np.ndarray:
    """The scalar-first unit quaternion (scalar part `>= 0`) of a rotation matrix `(..., 3, 3)`,
    the inverse of `rotation_matrix`. Shepperd's method in plain numpy (the planar flight calls it
    every step, and scipy's `Rotation` costs several times as much on arrays this small); the
    tests compare it with `quat_from_matrix_scipy`. `matrix` must be a rotation to round-off."""
    matrix = np.asarray(matrix, dtype=float)
    m = matrix.reshape(-1, 3, 3)
    m00, m11, m22 = m[:, 0, 0], m[:, 1, 1], m[:, 2, 2]
    d_w, d_x, d_y = m[:, 2, 1] - m[:, 1, 2], m[:, 0, 2] - m[:, 2, 0], m[:, 1, 0] - m[:, 0, 1]
    s_xy, s_xz, s_yz = m[:, 0, 1] + m[:, 1, 0], m[:, 0, 2] + m[:, 2, 0], m[:, 1, 2] + m[:, 2, 1]
    # `four_squares[:, k] = 4 q_k^2`; the largest is the one to divide by (never a small number).
    four_squares = np.stack(
        [
            1.0 + m00 + m11 + m22,
            1.0 + m00 - m11 - m22,
            1.0 - m00 + m11 - m22,
            1.0 - m00 - m11 + m22,
        ],
        axis=-1,
    )
    pick = np.argmax(four_squares, axis=-1)
    top = np.take_along_axis(four_squares, pick[:, None], axis=-1)[:, 0]
    # Row `k`: the quaternion times `4 q_k` when component `k` is the largest.
    candidates = np.stack(
        [
            np.stack([top, d_w, d_x, d_y], axis=-1),
            np.stack([d_w, top, s_xy, s_xz], axis=-1),
            np.stack([d_x, s_xy, top, s_yz], axis=-1),
            np.stack([d_y, s_xz, s_yz, top], axis=-1),
        ],
        axis=1,
    )
    q = np.take_along_axis(candidates, pick[:, None, None], axis=1)[:, 0, :]
    q = q / np.sqrt(np.sum(q * q, axis=-1, keepdims=True))
    q = np.where(q[:, :1] < 0.0, -q, q)
    return q.reshape(*matrix.shape[:-2], 4)


def quat_from_matrix_scipy(matrix: np.ndarray) -> np.ndarray:
    """`quat_from_matrix` through `scipy.spatial.transform.Rotation` (it also orthogonalises a
    matrix that is not quite a rotation), the reference the tests compare it with."""
    matrix = np.asarray(matrix, dtype=float)
    scalar_last = Rotation.from_matrix(matrix.reshape(-1, 3, 3)).as_quat()
    q = scalar_last[:, [3, 0, 1, 2]]
    q = np.where(q[:, :1] < 0.0, -q, q)
    return q.reshape(*matrix.shape[:-2], 4)


def quaternion_rate(q: np.ndarray, omega: np.ndarray) -> np.ndarray:
    """`dq/dt = 1/2 q (x) (0, omega)` (`eq:flight:m3`), `omega` the body rate in rocket axes:
    `q0' = -1/2 q_v . omega`, `q_v' = 1/2 (q0 omega + q_v x omega)`."""
    q = np.asarray(q, dtype=float)
    omega = np.asarray(omega, dtype=float)
    q_vector = q[..., 1:]
    scalar_rate = -0.5 * np.sum(q_vector * omega, axis=-1, keepdims=True)
    vector_rate = 0.5 * (q[..., :1] * omega + cross(q_vector, omega))
    return np.concatenate([scalar_rate, vector_rate], axis=-1)


def rotate_rocket_to_ned(q: np.ndarray, v_rocket: np.ndarray) -> np.ndarray:
    """Convenience wrapper: `rotation_matrix(q) @ v_rocket`, `v_rocket`: `(..., 3)` ->
    `(..., 3)`."""
    r = rotation_matrix(q)
    v = np.asarray(v_rocket, dtype=float)
    return np.einsum("...ij,...j->...i", r, v)
