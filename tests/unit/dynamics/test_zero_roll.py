"""The zero-roll frame of the point mass (architecture-dof-ekf §4.10) and `Dynamics.body_axes`."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.dynamics.attitude import rotation_matrix
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.dynamics.models import Planar, PointMass, SixDof
from rocket_physics.dynamics.rail import rail_attitude, rail_plane_normal
from rocket_physics.dynamics.zero_roll import zero_roll_axes, zero_roll_rate

RAIL = rail_direction_ned(80.0, 30.0)[np.newaxis]
NORMAL = rail_plane_normal(30.0)


def _velocity(t: float) -> tuple[np.ndarray, np.ndarray]:
    """A smooth 3D relative velocity and its time derivative."""
    v = np.array([40.0 + 5.0 * t, 25.0 * np.sin(0.7 * t), -150.0 + 12.0 * np.cos(0.4 * t)])
    a = np.array([5.0, 25.0 * 0.7 * np.cos(0.7 * t), -12.0 * 0.4 * np.sin(0.4 * t)])
    return v, a


def test_axes_are_a_right_handed_orthonormal_frame_with_x_along_the_velocity() -> None:
    v, _ = _velocity(1.3)
    frame = zero_roll_axes(v[np.newaxis], RAIL)
    assert frame.shape == (1, 3, 3)
    np.testing.assert_allclose(frame[0].T @ frame[0], np.eye(3), atol=1e-12)
    assert np.linalg.det(frame[0]) == pytest.approx(1.0)
    np.testing.assert_allclose(frame[0][:, 0], v / np.linalg.norm(v))


def test_y_axis_is_horizontal() -> None:
    v, _ = _velocity(0.4)
    frame = zero_roll_axes(v[np.newaxis], RAIL)
    assert frame[0][2, 1] == pytest.approx(0.0, abs=1e-14)


def test_on_the_rail_and_at_rest_the_axis_is_the_rail() -> None:
    v = np.array([[0.0, 0.0, 0.0], [30.0, 5.0, -80.0]])
    pinned = np.array([False, True])
    frame = zero_roll_axes(v, np.vstack([RAIL, RAIL]), pinned=pinned)
    for member in range(2):
        np.testing.assert_allclose(frame[member][:, 0], RAIL[0])
        np.testing.assert_allclose(frame[member][:, 1], NORMAL, atol=1e-12)


def test_vertical_flight_has_a_frame_from_the_fallback_and_no_roll_rate() -> None:
    v = np.array([[0.0, 0.0, -200.0]])
    a = np.array([[0.0, 3.0, -10.0]])
    frame = zero_roll_axes(v, RAIL, fallback_normal=NORMAL)
    np.testing.assert_allclose(frame[0][:, 1], NORMAL, atol=1e-12)
    omega = zero_roll_rate(v, a, RAIL, fallback_normal=NORMAL)
    assert np.all(np.isfinite(omega))
    assert omega[0, 0] == 0.0


def test_rate_matches_the_finite_difference_of_the_frame() -> None:
    h = 1e-5
    for t in (0.2, 1.7, 3.1):
        v, a = _velocity(t)
        r_plus = zero_roll_axes(_velocity(t + h)[0][np.newaxis], RAIL)[0]
        r_minus = zero_roll_axes(_velocity(t - h)[0][np.newaxis], RAIL)[0]
        r = zero_roll_axes(v[np.newaxis], RAIL)[0]
        skew = r.T @ (r_plus - r_minus) / (2 * h)  # R^T dR/dt = [omega x] in body axes
        expected = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
        omega = zero_roll_rate(v[np.newaxis], a[np.newaxis], RAIL)[0]
        np.testing.assert_allclose(omega, expected, atol=1e-6)


def test_a_horizontal_circle_turns_about_down_at_the_circle_rate() -> None:
    rate, speed, theta = 0.3, 100.0, 0.8
    v = speed * np.array([[np.cos(theta), np.sin(theta), 0.0]])
    a = speed * rate * np.array([[-np.sin(theta), np.cos(theta), 0.0]])
    omega = zero_roll_rate(v, a, RAIL)
    np.testing.assert_allclose(omega[0], [0.0, 0.0, rate], atol=1e-12)


def test_the_rate_is_zero_on_the_rail_and_at_rest() -> None:
    v = np.array([[30.0, 5.0, -80.0], [0.0, 0.0, 0.0]])
    a = np.array([[1.0, 2.0, 3.0], [1.0, 2.0, 3.0]])
    omega = zero_roll_rate(v, a, np.vstack([RAIL, RAIL]), pinned=np.array([True, False]))
    assert np.array_equal(omega, np.zeros((2, 3)))


# -- Dynamics.body_axes ---------------------------------------------------------------------------


def _kinematic_inputs(n_state: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    v, a = _velocity(0.9)
    y, dy = np.zeros((1, n_state)), np.zeros((1, n_state))
    y[0, 3:6], dy[0, 3:6] = v, a
    return y, dy, v[np.newaxis]


def test_point_mass_body_axes_follow_the_zero_roll_frame() -> None:
    y, dy, v_rel = _kinematic_inputs(7)
    kin = PointMass().body_axes(
        y, dy, v_rel, RAIL, on_rail=np.array([False]), released=np.array([False])
    )
    np.testing.assert_array_equal(kin.R, zero_roll_axes(v_rel, RAIL))
    np.testing.assert_array_equal(kin.omega, zero_roll_rate(v_rel, dy[:, 3:6], RAIL))
    assert np.array_equal(kin.alpha, np.zeros((1, 3)))


def test_point_mass_on_the_rail_has_the_rail_axes_and_no_rate() -> None:
    y, dy, v_rel = _kinematic_inputs(7)
    kin = PointMass().body_axes(
        y, dy, v_rel, RAIL, on_rail=np.array([True]), released=np.array([False])
    )
    np.testing.assert_allclose(kin.R[0][:, 0], RAIL[0])
    assert np.array_equal(kin.omega, np.zeros((1, 3)))


def _rigid_models() -> tuple[object, ...]:
    return (
        Planar(None, NORMAL),  # type: ignore[arg-type]  # body_axes does not look at the loads
        SixDof(None, NORMAL),  # type: ignore[arg-type]
    )


@pytest.mark.parametrize("model", _rigid_models())
def test_rigid_body_axes_come_from_the_state(model: object) -> None:
    y, dy, v_rel = _kinematic_inputs(14)
    quat = rail_attitude(RAIL, NORMAL)
    y[:, 7:11] = quat
    y[:, 11:14] = [0.0, 0.4, 0.0]
    dy[:, 11:14] = [0.0, -0.7, 0.0]
    kin = model.body_axes(y, dy, v_rel, RAIL, on_rail=np.array([False]), released=np.array([False]))  # type: ignore[attr-defined]
    np.testing.assert_allclose(kin.R, rotation_matrix(quat))
    np.testing.assert_array_equal(kin.omega, y[:, 11:14])
    np.testing.assert_array_equal(kin.alpha, dy[:, 11:14])


@pytest.mark.parametrize("model", _rigid_models())
def test_a_rigid_body_under_a_canopy_follows_the_zero_roll_frame(model: object) -> None:
    y, dy, v_rel = _kinematic_inputs(14)
    y[:, 7:11] = [1.0, 0.0, 0.0, 0.0]  # a frozen attitude that has nothing to do with the flow
    kin = model.body_axes(y, dy, v_rel, RAIL, on_rail=np.array([False]), released=np.array([True]))  # type: ignore[attr-defined]
    np.testing.assert_array_equal(kin.R, zero_roll_axes(v_rel, RAIL))
    np.testing.assert_array_equal(kin.omega, zero_roll_rate(v_rel, dy[:, 3:6], RAIL))
    assert np.array_equal(kin.alpha, np.zeros((1, 3)))
