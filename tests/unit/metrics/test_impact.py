"""metrics/impact.py: apogee above ground and impact from a finished run on flat ground at the
launch-site height (terrain.tex, "Current case: flat ground")."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.metrics.impact import apogee_above_ground, impact, landings
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.state import point_state
from rocket_physics.types.trajectory import Trajectory

SEA_LEVEL_SITE = LaunchFrame(earth="flat", latitude=0.0, elevation=0.0)


def _run(
    t: list[float],
    north: list[float],
    h: list[float],
    speed: list[float],
    east: list[float] | None = None,
) -> Trajectory:
    """One member. Position from `north`, `east` and altitude `h`; the speed is carried by a
    horizontal velocity, so the ground speed is `speed`."""
    layout = point_state()
    y = np.zeros((1, len(t), layout.n_state))
    y[0, :, 0] = north
    y[0, :, 1] = 0.0 if east is None else east
    y[0, :, 2] = -np.asarray(h)
    y[0, :, 3] = speed
    y[0, :, 6] = 1.0
    return Trajectory(t=np.asarray(t, dtype=float), y=y, layout=layout, frame=SEA_LEVEL_SITE)


# Site at 160 m, two samples on the pad, up to 260 m, down to ground between t=5 and t=6.
def _flight_ending_on_the_ground() -> Trajectory:
    return _run(
        t=[0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0],
        north=[0.0, 0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0],
        h=[160.0, 160.0, 220.0, 260.0, 230.0, 180.0, 140.0, 100.0],
        speed=[0.0, 0.0, 60.0, 0.0, 50.0, 60.0, 70.0, 80.0],
    )


def test_apogee_above_ground_subtracts_the_launch_height() -> None:
    np.testing.assert_allclose(apogee_above_ground(_flight_ending_on_the_ground()), [100.0])


def test_apogee_above_ground_takes_an_explicit_ground_height() -> None:
    np.testing.assert_allclose(apogee_above_ground(_flight_ending_on_the_ground(), 150.0), [110.0])


def test_impact_time_is_interpolated_between_the_two_samples_around_the_ground() -> None:
    # h_agl is 20 at t=5 and -20 at t=6: crossing at 5.5.
    result = impact(_flight_ending_on_the_ground())
    np.testing.assert_allclose(result.time, [5.5])
    assert result.landed.tolist() == [True]


def test_impact_position_ground_range_and_speed_use_the_same_interpolation() -> None:
    result = impact(_flight_ending_on_the_ground())
    np.testing.assert_allclose(result.north, [45.0])
    np.testing.assert_allclose(result.east, [0.0])
    np.testing.assert_allclose(result.ground_range, [45.0])
    np.testing.assert_allclose(result.speed, [65.0])


def test_the_pad_samples_at_the_start_do_not_count_as_impact() -> None:
    # Two samples at h_agl = 0 before the climb; the impact found is the real one.
    assert impact(_flight_ending_on_the_ground()).time[0] > 3.0


def test_a_run_that_ends_in_the_air_has_nan_impact() -> None:
    run = _run(
        t=[0.0, 1.0, 2.0, 3.0],
        north=[0.0, 0.0, 5.0, 10.0],
        h=[160.0, 200.0, 220.0, 210.0],
        speed=[0.0, 40.0, 20.0, 10.0],
    )
    result = impact(run)
    assert np.isnan(result.time).all() and np.isnan(result.north).all()
    assert np.isnan(result.ground_range).all() and np.isnan(result.speed).all()
    assert result.landed.tolist() == [False]


def test_a_rocket_that_never_leaves_the_pad_has_nan_impact() -> None:
    run = _run(t=[0.0, 1.0, 2.0], north=[0.0] * 3, h=[160.0] * 3, speed=[0.0] * 3)
    assert np.isnan(impact(run).time).all()


def test_a_run_whose_last_sample_is_exactly_on_the_ground_lands_at_that_sample() -> None:
    run = _run(
        t=[0.0, 1.0, 2.0, 3.0],
        north=[0.0, 1.0, 2.0, 3.0],
        h=[160.0, 200.0, 180.0, 160.0],
        speed=[0.0, 40.0, 30.0, 25.0],
    )
    result = impact(run)
    np.testing.assert_allclose(result.time, [3.0])
    np.testing.assert_allclose(result.speed, [25.0])


def test_a_vacuum_throw_lands_where_the_closed_form_says() -> None:
    # h = h0 + w t - g t^2 / 2, back at h0 when t = 2 w / g; north = u t.
    g, w, u, h0 = 9.80665, 80.0, 30.0, 160.0
    t = np.arange(0.0, 20.0, 0.01)
    run = _run(
        t=t.tolist(),
        north=(u * t).tolist(),
        h=(h0 + w * t - g * t**2 / 2).tolist(),
        speed=np.hypot(u, w - g * t).tolist(),
    )
    result = impact(run)
    t_hit = 2.0 * w / g
    assert result.time[0] == pytest.approx(t_hit, abs=2e-3)
    assert result.ground_range[0] == pytest.approx(u * t_hit, abs=0.1)
    assert result.speed[0] == pytest.approx(np.hypot(u, w), abs=0.05)


def test_ensemble_members_are_judged_separately() -> None:
    layout = point_state()
    y = np.zeros((2, 4, layout.n_state))
    y[:, :, 6] = 1.0
    y[0, :, 2] = -np.array([0.0, 50.0, 20.0, -10.0])  # lands
    y[1, :, 2] = -np.array([0.0, 50.0, 40.0, 30.0])  # still up
    y[0, :, 5] = -np.array([0.0, 10.0, -30.0, -40.0])  # Down velocity
    result = impact(
        Trajectory(t=np.array([0.0, 1.0, 2.0, 3.0]), y=y, layout=layout, frame=SEA_LEVEL_SITE)
    )
    assert result.landed.tolist() == [True, False]
    assert result.time[0] == pytest.approx(2.0 + 20.0 / 30.0)
    assert result.ground_range[0] == 0.0  # vertical flight: no horizontal motion
    assert np.isnan(result.ground_range[1])
    assert result.speed[0] == pytest.approx(30.0 + 10.0 * 20.0 / 30.0)  # |v| at the crossing


def test_ground_range_uses_both_horizontal_coordinates() -> None:
    run = _run(
        t=[0.0, 1.0, 2.0],
        north=[0.0, 30.0, 60.0],
        east=[0.0, 40.0, 80.0],
        h=[0.0, 10.0, -10.0],
        speed=[20.0, 20.0, 20.0],
    )
    np.testing.assert_allclose(impact(run).ground_range, [75.0])  # halfway: (45, 60)


def test_nan_samples_after_the_landing_do_not_hide_it() -> None:
    t = np.arange(13.0)
    h = 100.0 * t - 10.0 * t**2
    h[12] = np.nan
    run = _run(t=t.tolist(), north=[0.0] * 13, h=h.tolist(), speed=[10.0] * 13)
    np.testing.assert_allclose(impact(run).time, [10.0])


def test_nan_samples_before_the_landing_mean_not_landed() -> None:
    t = np.arange(13.0)
    h = 100.0 * t - 10.0 * t**2
    h[7] = np.nan
    run = _run(t=t.tolist(), north=[0.0] * 13, h=h.tolist(), speed=[10.0] * 13)
    assert impact(run).landed.tolist() == [False]


def test_ground_range_is_measured_from_the_launch_point() -> None:
    run = _run(
        t=[0.0, 1.0, 2.0],
        north=[100.0, 130.0, 160.0],
        h=[0.0, 10.0, -10.0],
        speed=[0.0, 10.0, 10.0],
    )
    result = impact(run)
    np.testing.assert_allclose(result.north, [145.0])
    np.testing.assert_allclose(result.ground_range, [45.0])


def test_landings_has_one_entry_per_member_and_none_where_not_landed() -> None:
    result = landings(impact(_flight_ending_on_the_ground()))
    assert result[0] is not None
    assert (result[0].time, result[0].north, result[0].speed) == (5.5, 45.0, 65.0)
    in_the_air = _run(t=[0.0, 1.0, 2.0], north=[0.0, 1.0, 2.0], h=[0.0, 5.0, 4.0], speed=[1.0] * 3)
    assert landings(impact(in_the_air)) == (None,)
