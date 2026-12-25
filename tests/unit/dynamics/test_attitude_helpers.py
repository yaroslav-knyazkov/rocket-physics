"""`quat_multiply`, `quat_exp`, `quat_from_matrix`: the quaternion helpers the rigid-body models
build on (scalar-first, Hamilton product). Expected values are hand-derived, not scipy's."""

from __future__ import annotations

import math

import numpy as np

from rocket_physics.dynamics.attitude import (
    quat_exp,
    quat_from_matrix,
    quat_multiply,
    rotation_matrix,
)

C45 = math.sqrt(2.0) / 2.0
IDENTITY = np.array([1.0, 0.0, 0.0, 0.0])


def test_multiplying_by_the_identity_changes_nothing() -> None:
    q = np.array([0.5, 0.5, -0.5, 0.5])
    np.testing.assert_allclose(quat_multiply(IDENTITY, q), q, atol=1e-15)
    np.testing.assert_allclose(quat_multiply(q, IDENTITY), q, atol=1e-15)


def test_hamilton_product_of_basis_quaternions() -> None:
    i, j, k = np.eye(4)[1], np.eye(4)[2], np.eye(4)[3]
    np.testing.assert_allclose(quat_multiply(i, j), k, atol=1e-15)  # ij = k
    np.testing.assert_allclose(quat_multiply(j, i), -k, atol=1e-15)  # ji = -k
    np.testing.assert_allclose(quat_multiply(i, i), -IDENTITY, atol=1e-15)  # i^2 = -1


def test_product_of_quaternions_is_the_product_of_their_rotations() -> None:
    a = np.array([C45, C45, 0.0, 0.0])  # 90 deg about x
    b = np.array([C45, 0.0, C45, 0.0])  # 90 deg about y
    np.testing.assert_allclose(
        rotation_matrix(quat_multiply(a, b)),
        rotation_matrix(a) @ rotation_matrix(b),
        atol=1e-12,
    )


def test_multiply_broadcasts_over_leading_axes() -> None:
    a = np.tile(IDENTITY, (3, 1))
    b = np.array([C45, C45, 0.0, 0.0])
    assert quat_multiply(a, b).shape == (3, 4)


def test_exp_of_a_rotation_vector_is_the_half_angle_quaternion() -> None:
    quarter_turn_about_z = quat_exp(np.array([0.0, 0.0, math.pi / 2.0]))
    np.testing.assert_allclose(quarter_turn_about_z, [C45, 0.0, 0.0, C45], atol=1e-15)


def test_exp_of_zero_is_the_identity_and_small_angles_stay_unit() -> None:
    np.testing.assert_array_equal(quat_exp(np.zeros(3)), IDENTITY)
    tiny = quat_exp(np.array([1e-12, -2e-12, 3e-12]))
    assert np.linalg.norm(tiny) == 1.0 or abs(np.linalg.norm(tiny) - 1.0) < 1e-15
    np.testing.assert_allclose(tiny[1:], [0.5e-12, -1e-12, 1.5e-12], rtol=1e-12)


def test_exp_handles_a_batch() -> None:
    rotvec = np.array([[0.0, 0.0, 0.0], [math.pi, 0.0, 0.0]])
    np.testing.assert_allclose(quat_exp(rotvec), [[1, 0, 0, 0], [0, 1, 0, 0]], atol=1e-15)


def test_from_matrix_inverts_rotation_matrix() -> None:
    q = np.array([0.5, 0.5, -0.5, 0.5])
    np.testing.assert_allclose(quat_from_matrix(rotation_matrix(q)), q, atol=1e-12)


def test_from_matrix_returns_the_scalar_part_non_negative() -> None:
    q = np.array([-C45, 0.0, -C45, 0.0])  # the same rotation as its negative
    result = quat_from_matrix(rotation_matrix(q))
    assert result[0] >= 0.0
    np.testing.assert_allclose(result, -q, atol=1e-12)


def test_from_matrix_handles_a_batch() -> None:
    qs = np.array([[1.0, 0.0, 0.0, 0.0], [C45, C45, 0.0, 0.0]])
    np.testing.assert_allclose(quat_from_matrix(rotation_matrix(qs)), qs, atol=1e-12)
