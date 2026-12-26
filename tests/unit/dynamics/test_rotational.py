"""Quaternion kinematics and the rigid-body equation under a moment."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.dynamics.attitude import quaternion_rate, rotation_matrix
from rocket_physics.dynamics.rotational import rigid_body_rates


def test_a_spin_about_x_from_the_identity_turns_the_vector_part() -> None:
    q_dot = quaternion_rate(np.array([1.0, 0.0, 0.0, 0.0]), np.array([2.0, 0.0, 0.0]))
    assert q_dot == pytest.approx([0.0, 1.0, 0.0, 0.0])


def test_the_attitude_matrix_turns_at_the_body_rate() -> None:
    """`R' = R [omega]x` for `v_ned = R v_rocket` and omega in rocket axes."""
    rng = np.random.default_rng(4)
    q = rng.standard_normal(4)
    q /= np.linalg.norm(q)
    omega = rng.standard_normal(3)
    eps = 1e-6
    r_now = rotation_matrix(q)
    r_next = rotation_matrix(q + eps * quaternion_rate(q, omega))
    skew = np.array([[0, -omega[2], omega[1]], [omega[2], 0, -omega[0]], [-omega[1], omega[0], 0]])
    assert (r_next - r_now) / eps == pytest.approx(r_now @ skew, abs=1e-5)


def test_torque_free_spin_about_a_principal_axis_does_not_change() -> None:
    inertia = np.diag([0.1, 0.5, 0.6])
    omega = np.array([3.0, 0.0, 0.0])
    _, omega_dot = rigid_body_rates(np.array([1.0, 0, 0, 0]), omega, np.zeros(3), inertia)
    assert np.array_equal(omega_dot, np.zeros(3))


def test_a_moment_accelerates_the_body_by_the_inverse_inertia() -> None:
    inertia = np.diag([0.1, 0.5, 0.6])
    _, omega_dot = rigid_body_rates(np.array([1.0, 0, 0, 0]), np.zeros(3), [1.0, 1.0, 3.0], inertia)
    assert omega_dot == pytest.approx([10.0, 2.0, 5.0])


def test_the_euler_term_matches_the_textbook_form() -> None:
    inertia = np.diag([1.0, 2.0, 3.0])
    omega = np.array([1.0, 2.0, 3.0])
    _, omega_dot = rigid_body_rates(np.array([1.0, 0, 0, 0]), omega, np.zeros(3), inertia)
    expected = [
        (2.0 - 3.0) * 2.0 * 3.0 / 1.0,
        (3.0 - 1.0) * 3.0 * 1.0 / 2.0,
        (1.0 - 2.0) * 1 * 2 / 3,
    ]
    assert omega_dot == pytest.approx(expected)


def test_a_batch_with_one_inertia_per_member_matches_the_members_one_by_one() -> None:
    rng = np.random.default_rng(11)
    q = rng.standard_normal((3, 4))
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    omega = rng.standard_normal((3, 3))
    moment = rng.standard_normal((3, 3))
    inertia = np.stack([np.diag([0.1 * (k + 1), 0.5 * (k + 1), 0.6 * (k + 1)]) for k in range(3)])
    q_dot, omega_dot = rigid_body_rates(q, omega, moment, inertia)
    for k in range(3):
        q_dot_k, omega_dot_k = rigid_body_rates(q[k], omega[k], moment[k], inertia[k])
        assert q_dot[k] == pytest.approx(q_dot_k)
        assert omega_dot[k] == pytest.approx(omega_dot_k)
