"""dynamics/attitude.py: `R(q)`, the rocket-to-ground(NED) direction cosine matrix built from a
scalar-first quaternion (architecture-stage3-ned.md §5). `rotation_matrix` is implemented by
wrapping `scipy.spatial.transform.Rotation` with an internal scalar-first -> scalar-last
reindex (§5.5, decision B) -- per the spec's own non-circularity requirement, these tests do
NOT just check that `rotation_matrix` agrees with scipy's own output for the reindexed
quaternion (that would only prove the reindex is self-consistent, not that it is correct).
Instead the expected matrices below are the §5.4 formula's values, computed by hand for each
quaternion and written out as literals -- independent of scipy entirely.
"""

from __future__ import annotations

import math

import numpy as np

from rocket_physics.dynamics.attitude import (
    quat_from_matrix,
    quat_from_matrix_scipy,
    rotate_rocket_to_ned,
    rotation_matrix,
    rotation_matrix_scipy,
)
from rocket_physics.dynamics.axis import cross

_SQRT2_OVER_2 = math.sqrt(2.0) / 2.0


def test_identity_quaternion_gives_the_identity_matrix() -> None:
    q = np.array([1.0, 0.0, 0.0, 0.0])
    np.testing.assert_allclose(rotation_matrix(q), np.eye(3), atol=1e-12)


def test_90_degree_rotation_about_x_matches_the_hand_derived_dcm() -> None:
    # q = (cos45, sin45, 0, 0) -- 90 deg about the rocket x-axis. Plugging q0=q1=sqrt(2)/2,
    # q2=q3=0 into the §5.4 formula by hand gives (c^2+s^2=1, c^2-s^2=cos90=0, 2cs=sin90=1):
    c = s = _SQRT2_OVER_2
    q = np.array([c, s, 0.0, 0.0])
    expected = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, 0.0, -1.0],
            [0.0, 1.0, 0.0],
        ]
    )
    np.testing.assert_allclose(rotation_matrix(q), expected, atol=1e-12)


def test_90_degree_rotation_about_y_matches_the_hand_derived_dcm() -> None:
    # q = (cos45, 0, sin45, 0) -- 90 deg about the rocket y-axis. Hand-expanding §5.4 with
    # q0=q2=sqrt(2)/2, q1=q3=0 gives this matrix (same cos90/sin90 substitutions as above).
    c = s = _SQRT2_OVER_2
    q = np.array([c, 0.0, s, 0.0])
    expected = np.array(
        [
            [0.0, 0.0, 1.0],
            [0.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0],
        ]
    )
    np.testing.assert_allclose(rotation_matrix(q), expected, atol=1e-12)


def test_180_degree_rotation_about_z_matches_the_hand_derived_dcm() -> None:
    # q = (cos90, 0, 0, sin90) = (0, 0, 0, 1) -- 180 deg about the rocket z-axis. Hand-expanding
    # §5.4 with q0=q1=q2=0, q3=1 gives diag(-1, -1, 1).
    q = np.array([0.0, 0.0, 0.0, 1.0])
    expected = np.array(
        [
            [-1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    np.testing.assert_allclose(rotation_matrix(q), expected, atol=1e-12)


def test_generic_non_axis_aligned_quaternion_matches_the_hand_derived_dcm() -> None:
    # q = (0.5, 0.5, 0.5, 0.5) is already unit norm (4 * 0.25 = 1): a 120 deg rotation about the
    # (1,1,1) axis. Hand-expanding every term of the §5.4 formula (all q_i^2 = 0.25, every
    # cross-term q_i*q_j = 0.25) collapses the matrix to the clean axis-cycle permutation below.
    q = np.array([0.5, 0.5, 0.5, 0.5])
    expected = np.array(
        [
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ]
    )
    np.testing.assert_allclose(rotation_matrix(q), expected, atol=1e-12)


def test_rotation_matrix_is_orthogonal_with_unit_determinant() -> None:
    quaternions = [
        np.array([1.0, 0.0, 0.0, 0.0]),
        np.array([_SQRT2_OVER_2, _SQRT2_OVER_2, 0.0, 0.0]),
        np.array([0.5, 0.5, 0.5, 0.5]),
        np.array([0.1, 0.2, 0.3, 0.4]),  # not unit norm -- see renormalization test below too
    ]
    for q in quaternions:
        r = rotation_matrix(q)
        np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-10)
        np.testing.assert_allclose(np.linalg.det(r), 1.0, atol=1e-10)


def test_a_non_unit_norm_quaternion_is_renormalized_before_use() -> None:
    # (2, 0, 0, 0) is not unit norm; after renormalizing it is exactly (1, 0, 0, 0), the
    # identity rotation -- proves the defensive renormalization actually runs, not just that it
    # is harmless for already-unit input.
    q = np.array([2.0, 0.0, 0.0, 0.0])
    np.testing.assert_allclose(rotation_matrix(q), np.eye(3), atol=1e-12)


def test_rotation_matrix_equals_the_scipy_route_for_random_unnormalised_quaternions() -> None:
    q = np.random.default_rng(3).standard_normal((50, 4))
    np.testing.assert_allclose(rotation_matrix(q), rotation_matrix_scipy(q), atol=1e-14)
    np.testing.assert_allclose(rotation_matrix(q[0]), rotation_matrix_scipy(q[0]), atol=1e-14)


def test_quat_from_matrix_equals_the_scipy_route_in_every_shepperd_branch() -> None:
    rng = np.random.default_rng(5)
    q = rng.standard_normal((400, 4))
    matrices = rotation_matrix(q)
    # half turns about each axis make each of the four candidates the largest
    half_turns = rotation_matrix(np.array([[0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1], [1, 0, 0, 0]]))
    for batch in (matrices, half_turns, matrices[0]):
        got, want = quat_from_matrix(batch), quat_from_matrix_scipy(batch)
        assert got.shape == want.shape
        np.testing.assert_allclose(got, want, atol=1e-12)
    np.testing.assert_allclose(rotation_matrix(quat_from_matrix(matrices)), matrices, atol=1e-12)


def test_cross_equals_numpy_cross_on_batches_and_single_vectors() -> None:
    rng = np.random.default_rng(4)
    a, b = rng.standard_normal((2, 20, 3))
    np.testing.assert_allclose(cross(a, b), np.cross(a, b), atol=1e-15)
    np.testing.assert_allclose(cross(a[0], b[0]), np.cross(a[0], b[0]), atol=1e-15)
    np.testing.assert_allclose(cross(a, b[0]), np.cross(a, b[0]), atol=1e-15)


def test_rotate_rocket_to_ned_applies_a_known_90_degree_rotation_to_a_basis_vector() -> None:
    # 90 deg about x sends the rocket y-axis to the ground z-axis (right-hand rule: x cross y
    # = z), independently verified via the hand-derived matrix in the test above
    # ([[1,0,0],[0,0,-1],[0,1,0]] @ (0,1,0) = (0,0,1)).
    c = s = _SQRT2_OVER_2
    q = np.array([c, s, 0.0, 0.0])
    v_rocket = np.array([0.0, 1.0, 0.0])
    np.testing.assert_allclose(
        rotate_rocket_to_ned(q, v_rocket), np.array([0.0, 0.0, 1.0]), atol=1e-12
    )


def test_rotation_matrix_supports_a_batch_of_quaternions() -> None:
    c = s = _SQRT2_OVER_2
    q_batch = np.array(
        [
            [1.0, 0.0, 0.0, 0.0],  # identity
            [c, s, 0.0, 0.0],  # 90 deg about x
        ]
    )
    expected = np.array(
        [
            np.eye(3),
            [
                [1.0, 0.0, 0.0],
                [0.0, 0.0, -1.0],
                [0.0, 1.0, 0.0],
            ],
        ]
    )
    result = rotation_matrix(q_batch)
    assert result.shape == (2, 3, 3)
    np.testing.assert_allclose(result, expected, atol=1e-12)


def test_rotate_rocket_to_ned_supports_a_batch_of_quaternions_and_vectors() -> None:
    c = s = _SQRT2_OVER_2
    q_batch = np.array(
        [
            [1.0, 0.0, 0.0, 0.0],  # identity
            [c, s, 0.0, 0.0],  # 90 deg about x
        ]
    )
    v_batch = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ]
    )
    expected = np.array(
        [
            [1.0, 0.0, 0.0],  # identity leaves (1,0,0) unchanged
            [0.0, 0.0, 1.0],  # 90 deg about x sends (0,1,0) -> (0,0,1)
        ]
    )
    result = rotate_rocket_to_ned(q_batch, v_batch)
    assert result.shape == (2, 3)
    np.testing.assert_allclose(result, expected, atol=1e-12)
