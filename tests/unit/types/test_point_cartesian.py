"""`point_cartesian` layout, flat `LaunchFrame` and the `Trajectory` accessors built on them
(architecture-eci-frames §3, §7). Frame axes are North, East, Down; altitude = elevation - Down.
"""

import json

import numpy as np
import pytest

from rocket_physics.errors import ConfigError
from rocket_physics.types.frames import REST_SPEED_EPS, LaunchFrame
from rocket_physics.types.state import point_cartesian_state, point_state
from rocket_physics.types.trajectory import Trajectory

FRAME = LaunchFrame(earth="flat", latitude=39.0, elevation=160.0)


def _trajectory(
    pos: list[float], vel: list[float], frame: LaunchFrame | None = FRAME
) -> Trajectory:
    layout = point_cartesian_state()
    y = np.zeros((1, 2, layout.n_state))
    y[..., layout.slices["pos"]] = pos
    y[..., layout.slices["vel"]] = vel
    y[..., layout.slices["mass"]] = 7.0
    return Trajectory(t=np.array([0.0, 1.0]), y=y, layout=layout, frame=frame)


def test_layout_is_pos_vel_mass_with_seven_columns() -> None:
    layout = point_cartesian_state()
    assert layout.kind == "point_cartesian"
    assert layout.fields == (("pos", 3), ("vel", 3), ("mass", 1))
    assert layout.n_state == 7
    assert layout.slices["vel"] == slice(3, 6)


def test_old_layouts_still_build() -> None:
    assert point_state(d=3).n_state == 7
    traj = Trajectory(t=np.zeros(1), y=np.zeros((1, 1, 3)), layout=point_state(d=1))
    assert traj.frame is None


def test_altitude_is_elevation_minus_down() -> None:
    traj = _trajectory([100.0, 200.0, -500.0], [0.0, 0.0, 0.0])
    np.testing.assert_allclose(traj.altitude, 660.0)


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


def test_cartesian_accessors_need_a_frame() -> None:
    traj = _trajectory([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], frame=None)
    with pytest.raises(ConfigError):
        _ = traj.altitude


def test_only_the_flat_earth_is_built() -> None:
    with pytest.raises(ConfigError):
        LaunchFrame(earth="wgs84", latitude=39.0, elevation=160.0)  # type: ignore[arg-type]


def test_to_dict_carries_the_frame_and_round_trips_through_json() -> None:
    traj = _trajectory([1.0, 2.0, -3.0], [4.0, 5.0, 6.0])
    payload = json.loads(json.dumps(traj.to_dict()))
    assert payload["layout"]["kind"] == "point_cartesian"
    rebuilt = Trajectory(
        t=np.array(payload["t"]),
        y=np.array(payload["y"]),
        layout=point_cartesian_state(),
        frame=LaunchFrame.from_dict(payload["frame"]),
    )
    assert rebuilt == traj


def test_trajectories_with_different_frames_compare_unequal() -> None:
    other = LaunchFrame(earth="flat", latitude=39.0, elevation=0.0)
    a = _trajectory([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    b = _trajectory([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], frame=other)
    assert a != b
