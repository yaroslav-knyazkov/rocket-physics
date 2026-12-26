"""The EKF pad phase: zero-velocity updates at rest and liftoff detected from the readings."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.constants import STANDARD_GRAVITY_M_S2 as G0
from rocket_physics.estimation.alignment import AlignmentSpec, align_on_pad
from rocket_physics.estimation.ekf import EkfNoise, ErrorStateEkf, FlightPhase

DT = 0.005
FIELD_NED = np.array([0.19, 0.0, 0.43])
SPEC = AlignmentSpec(accel_noise=0.002, accel_bias_std=0.02, gyro_noise=2e-4, mag_noise=0.01)
NOISE = EkfNoise(0.002, 2e-4, 1e-4, 1e-5)
REST = np.array([G0, 0.0, 0.0])  # vertical rail, body x up: the accelerometer reads +g on x
ZERO = np.zeros(3)


def aligned_filter(**kwargs) -> ErrorStateEkf:
    """Aligned on a vertical rail (body x up) from 200 noiseless-enough rest samples."""
    rng = np.random.default_rng(0)
    R = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])  # body x = up, y = east
    accel = R.T @ np.array([0.0, 0.0, -G0]) + rng.normal(0, 0.01, (200, 3))
    mag = R.T @ FIELD_NED + rng.normal(0, 0.005, (200, 3))
    gyro = rng.normal(0, 1e-3, (200, 3))
    alignment = align_on_pad(accel, gyro, dt=DT, spec=SPEC, magnetometer=mag, field_ned=FIELD_NED)
    return ErrorStateEkf(
        alignment.attitude,
        alignment.covariance,
        NOISE,
        gyro_bias=alignment.gyro_bias,
        zupt_std=0.01,
        **kwargs,
    )


def test_starts_on_the_pad_only_when_a_zupt_spread_is_given():
    assert aligned_filter().phase is FlightPhase.PAD
    flight = ErrorStateEkf(np.array([1.0, 0, 0, 0]), np.eye(15) * 1e-4, NOISE)
    assert flight.phase is FlightPhase.FLIGHT


def test_pad_at_rest_holds_zero_velocity_and_keeps_p_positive_definite():
    ekf = aligned_filter()
    rest = ekf.nominal.dcm.T @ np.array([0.0, 0.0, -G0])
    start_velocity_std = np.sqrt(ekf.estimate().covariance[3, 3])
    for _ in range(400):
        ekf.process_imu(rest, ekf.nominal.gyro_bias, DT)
    estimate = ekf.estimate()
    assert ekf.phase is FlightPhase.PAD
    assert np.linalg.norm(estimate.velocity) < 1e-4
    assert np.linalg.norm(estimate.position) < 1e-3
    assert estimate.std("velocity_n") < start_velocity_std
    P = estimate.covariance
    np.testing.assert_allclose(P, P.T, atol=1e-14)
    assert np.all(np.linalg.eigvalsh(P) > 0.0)


def test_without_zupt_the_velocity_error_would_drift_with_a_biased_reading():
    """What the pad updates are for: a reading 0.02 m/s^2 off drifts the velocity otherwise."""
    pad = aligned_filter()
    free = ErrorStateEkf(pad.nominal.attitude, pad.estimate().covariance, NOISE)
    biased_rest = pad.nominal.dcm.T @ np.array([0.0, 0.0, -G0]) + np.array([0.02, 0.0, 0.0])
    for _ in range(400):
        pad.process_imu(biased_rest, pad.nominal.gyro_bias, DT)
        free.process_imu(biased_rest, pad.nominal.gyro_bias, DT)
    assert np.linalg.norm(pad.nominal.velocity) < 0.1 * np.linalg.norm(free.nominal.velocity)


def thrust_reading(multiple_of_g: float) -> np.ndarray:
    return np.array([multiple_of_g * G0, 0.0, 0.0])


def test_liftoff_is_declared_after_the_debounce_and_only_then():
    ekf = aligned_filter()
    for _ in range(50):
        ekf.process_imu(REST, ZERO, DT)
    for k in range(1, 5):
        ekf.process_imu(thrust_reading(5.0), ZERO, DT)
        expected = FlightPhase.FLIGHT if k >= 3 else FlightPhase.PAD
        assert ekf.phase is expected, f"after {k} thrust samples"
    assert ekf.liftoff_time == pytest.approx(ekf.time - DT)


def test_a_short_spike_on_the_pad_is_not_a_liftoff():
    ekf = aligned_filter()
    for _ in range(3):
        for _ in range(2):  # two samples over the threshold, then quiet: the count restarts
            ekf.process_imu(thrust_reading(6.0), ZERO, DT)
        ekf.process_imu(REST, ZERO, DT)
    assert ekf.phase is FlightPhase.PAD
    assert ekf.liftoff_time is None


def test_threshold_and_debounce_are_settable():
    ekf = aligned_filter(liftoff_threshold_g=1.5, liftoff_samples=1)
    ekf.process_imu(thrust_reading(1.6), ZERO, DT)
    assert ekf.phase is FlightPhase.FLIGHT


def test_samples_over_the_threshold_are_not_zero_velocity_updated():
    ekf = aligned_filter()
    ekf.process_imu(thrust_reading(5.0), ZERO, DT)
    up_speed = -ekf.nominal.velocity[2]
    assert up_speed > 0.15  # about (5 - 1) g dt = 0.2 m/s, not pulled back to zero


def test_after_liftoff_the_filter_integrates_and_stops_zero_velocity_updates():
    ekf = aligned_filter()
    for _ in range(3):
        ekf.process_imu(thrust_reading(5.0), ZERO, DT)
    assert ekf.phase is FlightPhase.FLIGHT
    for _ in range(100):
        ekf.process_imu(thrust_reading(5.0), ZERO, DT)
    speed = -ekf.nominal.velocity[2]
    assert speed == pytest.approx(4 * G0 * 103 * DT, rel=0.02)


def relative_filter(**kwargs) -> ErrorStateEkf:
    return aligned_filter(pad_specific_force=G0, pad_specific_force_std=0.01, **kwargs)


def test_a_low_thrust_to_weight_rocket_is_a_liftoff_when_the_threshold_follows_the_pad():
    ekf = relative_filter()  # 1.85 g reads below the old fixed 2 g
    for _ in range(50):
        ekf.process_imu(REST, ZERO, DT)
    for _ in range(3):
        ekf.process_imu(thrust_reading(1.85), ZERO, DT)
    assert ekf.phase is FlightPhase.FLIGHT
    fixed = aligned_filter()
    for _ in range(10):
        fixed.process_imu(thrust_reading(1.85), ZERO, DT)
    assert fixed.phase is FlightPhase.PAD  # the fixed 2 g never fires: what this replaces


def test_a_thrust_to_weight_ratio_of_1_2_triggers_and_noise_on_the_pad_does_not():
    ekf = relative_filter()
    rng = np.random.default_rng(1)
    for _ in range(2000):
        ekf.process_imu(REST + rng.normal(0.0, 0.01, 3), ZERO, DT)
    assert ekf.phase is FlightPhase.PAD
    for _ in range(3):
        ekf.process_imu(thrust_reading(1.2), ZERO, DT)
    assert ekf.phase is FlightPhase.FLIGHT


def test_zero_velocity_updates_stop_before_the_threshold_when_the_reading_trends_up():
    ekf = relative_filter()
    for _ in range(20):
        ekf.process_imu(REST, ZERO, DT)
    ekf.process_imu(thrust_reading(1.07), ZERO, DT)  # past half way (1.05 g), below 1.1 g
    assert ekf.phase is FlightPhase.PAD
    assert -ekf.nominal.velocity[2] > 0.0  # integrated, not pulled back to zero


def test_the_absolute_threshold_overrides_the_pad_reference():
    ekf = relative_filter(liftoff_threshold_g=3.0)
    for _ in range(10):
        ekf.process_imu(thrust_reading(1.85), ZERO, DT)
    assert ekf.phase is FlightPhase.PAD


def test_two_gated_out_baro_readings_on_the_pad_are_motion():
    ekf = relative_filter()
    for _ in range(20):
        ekf.process_imu(REST, ZERO, DT)
    assert not ekf.update_baro(500.0, 1.0)
    assert ekf.phase is FlightPhase.PAD
    assert not ekf.update_baro(500.0, 1.0)
    assert ekf.phase is FlightPhase.FLIGHT
