"""Delayed GPS fixes: replay gives what an on-time update would, treating the fix as current does
not, and a fix older than the buffer is refused with a readable message."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.constants import STANDARD_GRAVITY_M_S2 as G0
from rocket_physics.estimation.ekf import (
    EkfNoise,
    ErrorStateEkf,
    ReplayBufferError,
    diagonal_covariance,
)

DT = 0.01
UP_ACCEL = 20.0  # m/s^2, the rocket climbs with a constant acceleration
V0_UP = 100.0  # m/s at t = 0
LEVER = np.array([0.5, 0.0, 0.1])
GPS_STD = (0.5, 0.8, 0.1)  # horizontal, vertical, velocity
BARO_STD = 1.0
NOISE = EkfNoise(0.01, 1e-4, 1e-4, 1e-6)
RATE = np.array([0.1, 0.05, 0.0])
FORCE = np.array([0.0, 0.0, -UP_ACCEL - G0])  # identity attitude: body = NED


def make_filter(horizon: float) -> ErrorStateEkf:
    """Starts with a 5 m position error; everything else exact."""
    return ErrorStateEkf(
        np.array([1.0, 0.0, 0.0, 0.0]),
        diagonal_covariance(5.0, 0.5, 0.01, 0.01, 0.001),
        NOISE,
        position=np.array([0.0, 0.0, 5.0]),
        velocity=np.array([0.0, 0.0, -V0_UP]),
        replay_horizon=horizon,
    )


def truth_height(t: float) -> float:
    return V0_UP * t + 0.5 * UP_ACCEL * t**2


def fix_at(t: float) -> dict:
    """A noiseless GPS fix of the antenna at time `t` (attitude held, so antenna = IMU + lever)."""
    return dict(
        position=np.array([0.0, 0.0, -truth_height(t)]) + LEVER,
        velocity=np.array([0.0, 0.0, -(V0_UP + UP_ACCEL * t)]),
        horizontal_std=GPS_STD[0],
        vertical_std=GPS_STD[1],
        velocity_std=GPS_STD[2],
        lever=LEVER,
    )


def baro(ekf: ErrorStateEkf, t: float) -> None:
    ekf.update_baro(truth_height(t), BARO_STD)


def run_reference(fix_time: float, steps: int, baro_steps: tuple[int, ...]) -> ErrorStateEkf:
    """The same flight with the fix delivered on time, at `fix_time` (steps are 10 ms)."""
    ekf = make_filter(0.0)
    fixed = False
    for i in range(steps):
        t0 = i * DT
        if not fixed and t0 <= fix_time < t0 + DT - 1e-12:
            if fix_time > t0 + 1e-12:  # mid-step: split the step around the fix
                ekf.predict(FORCE, RATE, fix_time - t0)
                ekf.update_gps(**fix_at(fix_time))
                ekf.predict(FORCE, RATE, t0 + DT - fix_time)
            else:
                ekf.update_gps(**fix_at(fix_time))
                ekf.predict(FORCE, RATE, DT)
            fixed = True
        else:
            ekf.predict(FORCE, RATE, DT)
        if i + 1 in baro_steps:
            baro(ekf, (i + 1) * DT)
    return ekf


def run_delayed(
    fix_time: float, latency: float, steps: int, baro_steps: tuple[int, ...], horizon: float
) -> ErrorStateEkf:
    ekf = make_filter(horizon)
    arrival_step = round((fix_time + latency) / DT)
    for i in range(steps):
        ekf.predict(FORCE, RATE, DT)
        if i + 1 in baro_steps:
            baro(ekf, (i + 1) * DT)
        if i + 1 == arrival_step:
            ekf.update_gps_delayed(fix_time, **fix_at(fix_time))
    return ekf


def assert_same_filter(a: ErrorStateEkf, b: ErrorStateEkf) -> None:
    assert a.time == pytest.approx(b.time)
    np.testing.assert_allclose(a.nominal.position, b.nominal.position, atol=1e-8)
    np.testing.assert_allclose(a.nominal.velocity, b.nominal.velocity, atol=1e-8)
    np.testing.assert_allclose(a.nominal.attitude, b.nominal.attitude, atol=1e-10)
    np.testing.assert_allclose(a.estimate().covariance, b.estimate().covariance, atol=1e-9)


@pytest.mark.parametrize("fix_time", [0.30, 0.3033, 0.3099])
def test_replay_equals_an_update_at_the_true_time(fix_time):
    """On a step boundary or inside a step, with a baro update in between and one at the end."""
    baro_steps = (36, 55)
    replayed = run_delayed(fix_time, latency=0.2, steps=55, baro_steps=baro_steps, horizon=0.5)
    reference = run_reference(fix_time, steps=55, baro_steps=baro_steps)
    assert_same_filter(replayed, reference)


def test_replay_removes_the_velocity_times_latency_bias():
    fix_time, latency, steps = 0.30, 0.20, 50
    now = steps * DT
    replayed = run_delayed(fix_time, latency, steps, (), horizon=0.5)

    # The same fix treated as if it were current: valid at 0.30 s but used at 0.50 s.
    naive = make_filter(0.0)
    for _ in range(steps):
        naive.predict(FORCE, RATE, DT)
    naive.update_gps(**fix_at(fix_time))

    true_p = np.array([0.0, 0.0, -truth_height(now)])
    replay_error = np.linalg.norm(replayed.nominal.position - true_p)
    naive_error = np.linalg.norm(naive.nominal.position - true_p)
    expected_bias = (V0_UP + UP_ACCEL * 0.4) * latency  # about 24 m
    assert replay_error < 1.0  # what is left of the 5 m start error after one 0.8 m fix
    assert naive_error > 0.5 * expected_bias
    assert naive_error > 10.0 * replay_error


def test_fix_older_than_the_buffer_gives_a_readable_error():
    ekf = make_filter(0.1)
    for _ in range(50):
        ekf.predict(FORCE, RATE, DT)
    assert ekf.oldest_replayable_time == pytest.approx(0.39, abs=DT)
    with pytest.raises(
        ReplayBufferError, match=r"replay buffer starts at t = 0\.39.*raise replay_horizon"
    ):
        ekf.update_gps_delayed(0.2, **fix_at(0.2))


def test_buffer_is_bounded_by_the_horizon():
    ekf = make_filter(0.1)
    for i in range(500):
        ekf.predict(FORCE, RATE, DT)
        if i % 5 == 0:
            baro(ekf, ekf.time)
    assert len(ekf._steps) <= 12
    assert len(ekf._update_log) <= 12


def test_without_a_buffer_a_late_fix_is_refused_but_a_current_one_works():
    ekf = make_filter(0.0)
    for _ in range(10):
        ekf.predict(FORCE, RATE, DT)
    with pytest.raises(ReplayBufferError, match="replay_horizon = 0"):
        ekf.update_gps_delayed(0.05, **fix_at(0.05))
    assert ekf.update_gps_delayed(ekf.time, **fix_at(ekf.time)) == (True, True)


def test_fix_from_the_future_is_refused():
    ekf = make_filter(0.5)
    ekf.predict(FORCE, RATE, DT)
    with pytest.raises(ValueError, match="future"):
        ekf.update_gps_delayed(1.0, **fix_at(1.0))


def test_rejected_late_fix_is_counted_once_and_does_not_change_the_state():
    ekf = make_filter(0.5)
    for _ in range(30):
        ekf.predict(FORCE, RATE, DT)
    before = ekf.nominal
    bad = fix_at(0.1)
    bad["position"] = bad["position"] + np.array([500.0, 0.0, 0.0])
    ok_position, _ = ekf.update_gps_delayed(0.1, **bad)
    assert not ok_position
    assert ekf.rejected_count["gps_position"] == 1
    # The velocity part was good, so the state moved a little through it, never by the bad position.
    assert np.linalg.norm(ekf.nominal.position - before.position) < 1.0


def test_two_late_fixes_arriving_in_the_wrong_order_end_in_the_same_filter():
    """A fix valid at 0.2 s that reaches the filter after one valid at 0.3 s."""
    steps = 50
    late_first = make_filter(0.5)
    reference = make_filter(0.5)
    for ekf, order in ((late_first, (0.3, 0.2)), (reference, (0.2, 0.3))):
        for i in range(steps):
            ekf.predict(FORCE, RATE, DT)
            if i + 1 == steps:
                for t in order:
                    ekf.update_gps_delayed(t, **fix_at(t))
    assert_same_filter(late_first, reference)
