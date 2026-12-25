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
(`rotation_matrix`, see its docstring) and documents explicitly so no call site has to guess at
it. `rotation_matrix`'s own unit tests check the §5.4 formula's hand-computed numeric values
independently of scipy (not just scipy's self-consistency) precisely to catch a wrong reindex,
per the architecture spec's explicit non-circularity requirement.

Scope, as directed: one small, isolated, pure utility that constructs/applies `R(q)` -- not
wiring it into a planar or 6-DOF dynamics (only the point-mass dynamics exists; the attitude-
rotation *primitive* itself moves out of `\\restodo`).
"""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation


def rotation_matrix(q: np.ndarray) -> np.ndarray:
    """q: `(..., 4)` scalar-first unit quaternion `(q0, q1, q2, q3)`, `q0` the scalar part -- the
    project convention (`flight.tex` kinematics, `conventions.tex` notation), NOT scipy's own
    `[x, y, z, w]` scalar-last order. Returns `R(q)`: `(..., 3, 3)`, the rocket-to-ground(NED)
    direction cosine matrix (`eq:flight:m3`), s.t. `v_ground = R(q) @ v_rocket`.

    Internally: renormalizes `q` (`flight.tex` warns the unit-norm constraint is not preserved
    numerically by the integrator), reindexes scalar-first -> scalar-last once
    (`[q1, q2, q3, q0]`) and delegates to
    `scipy.spatial.transform.Rotation.from_quat(...).as_matrix()`. This is the ONLY place in the
    module the reindex happens -- no other function re-derives it.
    """
    q = np.asarray(q, dtype=float)
    leading_shape = q.shape[:-1]
    q_flat = q.reshape(-1, 4)

    norm = np.linalg.norm(q_flat, axis=-1, keepdims=True)
    q_flat = q_flat / norm

    # The one and only reindex: scalar-first (q0, q1, q2, q3) -> scipy's scalar-last [x, y, z, w].
    q_scalar_last = q_flat[:, [1, 2, 3, 0]]

    matrices = Rotation.from_quat(q_scalar_last).as_matrix()  # always (N, 3, 3) for 2-D input
    return matrices.reshape(*leading_shape, 3, 3)


def quaternion_rate(q: np.ndarray, omega: np.ndarray) -> np.ndarray:
    """`dq/dt = 1/2 q (x) (0, omega)` (`eq:flight:m3`), `omega` the body rate in rocket axes:
    `q0' = -1/2 q_v . omega`, `q_v' = 1/2 (q0 omega + q_v x omega)`."""
    q = np.asarray(q, dtype=float)
    omega = np.asarray(omega, dtype=float)
    q_vector = q[..., 1:]
    scalar_rate = -0.5 * np.sum(q_vector * omega, axis=-1, keepdims=True)
    vector_rate = 0.5 * (q[..., :1] * omega + np.cross(q_vector, omega))
    return np.concatenate([scalar_rate, vector_rate], axis=-1)


def rotate_rocket_to_ned(q: np.ndarray, v_rocket: np.ndarray) -> np.ndarray:
    """Convenience wrapper: `rotation_matrix(q) @ v_rocket`, `v_rocket`: `(..., 3)` ->
    `(..., 3)`."""
    r = rotation_matrix(q)
    v = np.asarray(v_rocket, dtype=float)
    return np.einsum("...ij,...j->...i", r, v)
