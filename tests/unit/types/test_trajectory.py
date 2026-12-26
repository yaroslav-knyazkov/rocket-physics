"""Trajectory: t: (K,), y: (N, K, n_state), layout, aux, frame (§5.2, §5.3, eci-frames §3, §7).

Seam: constructing a Trajectory and reading it back through named accessors — callers never index
a raw column (§5.2), so a metric survives a later change of layout. Frame axes are North, East,
Down; altitude = elevation - Down.
"""

import json

import numpy as np
import pytest

from rocket_physics.errors import ConfigError
from rocket_physics.types.frames import REST_SPEED_EPS, LaunchFrame
from rocket_physics.types.state import State, planar_state, point_state
from rocket_physics.types.trajectory import Trajectory

FRAME = LaunchFrame(earth="flat", latitude=39.0, elevation=160.0)


def _trajectory(
    pos: list[float],
    vel: list[float],
    frame: LaunchFrame | None = FRAME,
    n_members: int = 1,
    n_steps: int = 2,
) -> Trajectory:
    layout = point_state()
    y = np.zeros((n_members, n_steps, layout.n_state))
    y[..., layout.slices["pos"]] = pos
    y[..., layout.slices["vel"]] = vel
    y[..., layout.slices["mass"]] = 7.0
    return Trajectory(t=np.linspace(0.0, 1.0, n_steps), y=y, layout=layout, frame=frame)


# -- shape checks ---------------------------------------------------------------------------


def test_trajectory_rejects_a_y_whose_k_does_not_match_t() -> None:
    layout = point_state()
    with pytest.raises(ConfigError):
        Trajectory(t=np.linspace(0.0, 1.0, 5), y=np.zeros((1, 4, layout.n_state)), layout=layout)


def test_trajectory_rejects_a_y_whose_last_axis_does_not_match_the_layout() -> None:
    with pytest.raises(ConfigError):
        Trajectory(t=np.linspace(0.0, 1.0, 4), y=np.zeros((1, 4, 3)), layout=point_state())


def test_trajectory_rejects_an_aux_array_with_the_wrong_shape() -> None:
    layout = point_state()
    y = np.zeros((2, 4, layout.n_state))
    with pytest.raises(ConfigError):
        Trajectory(
            t=np.linspace(0.0, 1.0, 4), y=y, layout=layout, aux={"mach_warning": np.zeros((2, 5))}
        )


def test_trajectory_accepts_an_aux_array_shaped_like_the_ensemble_and_step_axes() -> None:
    layout = point_state()
    y = np.zeros((2, 4, layout.n_state))
    traj = Trajectory(
        t=np.linspace(0.0, 1.0, 4), y=y, layout=layout, aux={"mach_warning": np.zeros((2, 4))}
    )
    assert traj.aux["mach_warning"].shape == (2, 4)


def test_trajectory_rejects_a_non_1d_time_array() -> None:
    layout = point_state()
    with pytest.raises(ConfigError):
        Trajectory(t=np.zeros((4, 1)), y=np.zeros((1, 4, layout.n_state)), layout=layout)


# -- accessors, from hand-computed values ------------------------------------------------------


def test_altitude_is_elevation_minus_down() -> None:
    traj = _trajectory([100.0, 200.0, -500.0], [0.0, 0.0, 0.0])
    np.testing.assert_allclose(traj.altitude, 660.0)


def test_accessors_keep_the_ensemble_axis() -> None:
    traj = _trajectory([0.0, 0.0, 0.0], [1.0, 2.0, 2.0], n_members=3, n_steps=4)
    assert traj.altitude.shape == (3, 4)
    np.testing.assert_allclose(traj.speed, 3.0)


def test_speed_and_angles_from_hand_computed_velocity() -> None:
    traj = _trajectory([0.0, 0.0, 0.0], [30.0, 40.0, -120.0])  # |v| = 130, 120 up
    np.testing.assert_allclose(traj.speed, 130.0)
    np.testing.assert_allclose(traj.flight_path_angle, np.arcsin(120.0 / 130.0))
    np.testing.assert_allclose(traj.heading, np.arctan2(40.0, 30.0))


def test_descending_flight_path_angle_is_negative() -> None:
    traj = _trajectory([0.0, 0.0, 0.0], [10.0, 0.0, 10.0])
    np.testing.assert_allclose(traj.flight_path_angle, -np.pi / 4)


def test_angles_are_nan_at_rest_and_heading_is_nan_in_vertical_flight() -> None:
    at_rest = _trajectory([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    assert np.isnan(at_rest.flight_path_angle).all()
    assert np.isnan(at_rest.heading).all()
    vertical = _trajectory([0.0, 0.0, 0.0], [0.0, 0.0, -50.0])
    np.testing.assert_allclose(vertical.flight_path_angle, np.pi / 2)
    assert np.isnan(vertical.heading).all()
    assert REST_SPEED_EPS == 1e-6


def test_site_position_velocity_and_downrange() -> None:
    traj = _trajectory([300.0, 400.0, -500.0], [1.0, 2.0, 3.0])
    np.testing.assert_allclose(traj.position_site[0, 0], [300.0, 400.0, -500.0])
    np.testing.assert_allclose(traj.velocity_site[0, 0], [1.0, 2.0, 3.0])
    np.testing.assert_allclose(traj.downrange, 500.0)


def test_accessors_need_a_frame() -> None:
    traj = _trajectory([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], frame=None)
    with pytest.raises(ConfigError):
        _ = traj.altitude


def test_accessors_read_the_point_columns_of_a_rigid_body_layout() -> None:
    layout = planar_state()
    y = np.zeros((1, 1, layout.n_state))
    y[..., 0:3] = [300.0, 400.0, -500.0]
    y[..., 3:6] = [1.0, 2.0, 3.0]
    traj = Trajectory(t=np.zeros(1), y=y, layout=layout, frame=FRAME)
    np.testing.assert_allclose(traj.position_site[0, 0], [300.0, 400.0, -500.0])
    np.testing.assert_allclose(traj.velocity_site[0, 0], [1.0, 2.0, 3.0])


def test_accessors_need_the_named_fields_in_the_layout() -> None:
    layout = State(kind="point", fields=(("mass", 1),), n_state=1)
    traj = Trajectory(t=np.zeros(1), y=np.zeros((1, 1, 1)), layout=layout, frame=FRAME)
    with pytest.raises(ConfigError):
        _ = traj.position_site


def test_only_the_flat_earth_is_built() -> None:
    with pytest.raises(ConfigError):
        LaunchFrame(earth="wgs84", latitude=39.0, elevation=160.0)  # type: ignore[arg-type]


# -- equality, hashing, JSON ------------------------------------------------------------------


def test_to_dict_carries_the_frame_and_round_trips_through_json() -> None:
    traj = _trajectory([1.0, 2.0, -3.0], [4.0, 5.0, 6.0], n_members=2, n_steps=3)
    payload = json.loads(json.dumps(traj.to_dict()))
    assert payload["layout"]["kind"] == "point"
    assert "d" not in payload["layout"]
    rebuilt = Trajectory(
        t=np.array(payload["t"]),
        y=np.array(payload["y"]),
        layout=point_state(),
        frame=LaunchFrame.from_dict(payload["frame"]),
    )
    assert rebuilt == traj


def test_to_dict_includes_aux_arrays_json_safely() -> None:
    layout = point_state()
    traj = Trajectory(
        t=np.linspace(0.0, 1.0, 3),
        y=np.zeros((1, 3, layout.n_state)),
        layout=layout,
        aux={"mach_warning": np.array([[0, 0, 1]])},
    )
    payload = json.loads(json.dumps(traj.to_dict()))
    assert payload["aux"]["mach_warning"] == [[0, 0, 1]]


def test_equal_trajectories_with_array_fields_compare_equal_without_crashing() -> None:
    # The dataclass-default __eq__ tuple-compares the fields, and `self.y == other.y` for a
    # multi-element ndarray raises ValueError instead of ever reaching a bool.
    a = _trajectory([0.0, 0.0, 0.0], [1.0, 2.0, 3.0], n_members=2, n_steps=3)
    b = _trajectory([0.0, 0.0, 0.0], [1.0, 2.0, 3.0], n_members=2, n_steps=3)
    assert a == b


def test_trajectories_with_different_y_compare_unequal() -> None:
    a = _trajectory([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    b = _trajectory([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    b.y[0, 0, 0] += 1.0
    assert a != b


def test_trajectories_with_different_frames_compare_unequal() -> None:
    other = LaunchFrame(earth="flat", latitude=39.0, elevation=0.0)
    a = _trajectory([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    b = _trajectory([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], frame=other)
    assert a != b


def test_trajectory_is_explicitly_unhashable() -> None:
    # It holds numpy arrays and a dict (`aux`): a silent identity-based hash would be worse than
    # a clear TypeError.
    with pytest.raises(TypeError):
        hash(_trajectory([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]))
