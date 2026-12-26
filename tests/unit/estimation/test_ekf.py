"""The error-state EKF: Jacobians against finite differences, behaviour of each update, gating,
the CG conversion, and a consistency check (NEES) on a synthetic flight."""

from __future__ import annotations

from collections.abc import Callable

import numpy as np
import pytest

from rocket_physics.constants import STANDARD_GRAVITY_M_S2 as G0
from rocket_physics.estimation.ekf import (
    ERROR_STATE_NAMES,
    EkfNoise,
    ErrorStateEkf,
    NominalState,
    as_vertical_estimate,
    baro_model,
    diagonal_covariance,
    error_state,
    gps_position_model,
    gps_velocity_model,
    magnetometer_model,
    propagate_nominal,
    quat_exp,
    quat_to_dcm,
    to_cg,
    transition_matrix,
    zero_velocity_model,
)

RNG = np.random.default_rng(7)


def random_nominal(with_baro_bias: bool) -> NominalState:
    q = quat_exp(RNG.normal(size=3))
    return NominalState(
        RNG.normal(size=3) * 100,
        RNG.normal(size=3) * 50,
        q / np.linalg.norm(q),
        RNG.normal(size=3) * 0.1,
        RNG.normal(size=3) * 0.01,
        0.7 if with_baro_bias else None,
    )


def numeric_jacobian(
    model: Callable[[NominalState], tuple[np.ndarray, np.ndarray]], x: NominalState
) -> np.ndarray:
    eps = 1e-6
    n = x.error_dim
    columns = []
    for i in range(n):
        e = np.zeros(n)
        e[i] = eps
        columns.append((model(x.inject(e))[0] - model(x.inject(-e))[0]) / (2 * eps))
    return np.array(columns).T


# --- Jacobians ----------------------------------------------------------------------------------


@pytest.mark.parametrize("with_baro_bias", [False, True])
def test_measurement_jacobians_match_finite_differences(with_baro_bias: bool) -> None:
    x = random_nominal(with_baro_bias)
    lever = np.array([0.4, -0.1, 0.2])
    w_measured = np.array([0.3, -0.5, 0.8])
    field = np.array([18.0, 2.0, 42.0])
    models = {
        "baro": baro_model,
        "gps_position": lambda s: gps_position_model(s, lever),
        # The body rate is w~ - b_g, so the model must see the perturbed gyro bias.
        "gps_velocity": lambda s: gps_velocity_model(s, lever, w_measured - s.gyro_bias),
        "mag": lambda s: magnetometer_model(s, field),
        "zupt": zero_velocity_model,
    }
    for name, model in models.items():
        analytic = model(x)[1]
        np.testing.assert_allclose(analytic, numeric_jacobian(model, x), atol=1e-6, err_msg=name)


@pytest.mark.parametrize("with_baro_bias", [False, True])
def test_transition_matrix_matches_the_discrete_prediction(with_baro_bias: bool) -> None:
    x = random_nominal(with_baro_bias)
    f_measured = np.array([4.0, -2.0, -15.0])
    w_measured = np.array([0.4, 0.2, -0.6])
    dt = 0.01
    F = transition_matrix(x, f_measured, w_measured, dt)
    nominal_after = propagate_nominal(x, f_measured, w_measured, dt, G0)
    for i in range(x.error_dim):
        dx = np.zeros(x.error_dim)
        dx[i] = 1e-5
        true_after = propagate_nominal(x.inject(dx), f_measured, w_measured, dt, G0)
        np.testing.assert_allclose(
            error_state(true_after, nominal_after),
            F @ dx,
            atol=1e-9,
            err_msg=ERROR_STATE_NAMES[i],
        )


# --- Prediction ---------------------------------------------------------------------------------


def make_filter(**kwargs: object) -> ErrorStateEkf:
    noise = EkfNoise(0.05, 0.002, 1e-4, 1e-5)
    P0 = diagonal_covariance(1.0, 0.5, 0.02, 0.05, 0.005)
    return ErrorStateEkf(np.array([1.0, 0, 0, 0]), P0, noise, **kwargs)  # type: ignore[arg-type]


def test_at_rest_the_accelerometer_cancels_gravity() -> None:
    ekf = make_filter()
    for _ in range(100):
        ekf.predict(np.array([0.0, 0.0, -G0]), np.zeros(3), 0.01)
    est = ekf.estimate()
    np.testing.assert_allclose(est.position, 0.0, atol=1e-9)
    np.testing.assert_allclose(est.velocity, 0.0, atol=1e-9)
    assert est.time == pytest.approx(1.0)


def test_free_fall_reading_zero_gives_gravity_acceleration() -> None:
    ekf = make_filter()
    ekf.predict(np.zeros(3), np.zeros(3), 2.0)
    est = ekf.estimate()
    assert est.velocity[2] == pytest.approx(2 * G0)
    assert est.position[2] == pytest.approx(0.5 * G0 * 4)
    assert est.vertical_speed == pytest.approx(-2 * G0)


def test_constant_rate_turns_the_attitude() -> None:
    ekf = make_filter()
    for _ in range(100):
        ekf.predict(np.array([0.0, 0.0, -G0]), np.array([0.0, 0.0, 0.5]), 0.01)  # 0.5 rad/s yaw
    yaw = ekf.estimate().euler_deg()[2]
    assert yaw == pytest.approx(np.degrees(0.5))


def test_a_turning_body_integrates_the_specific_force_at_the_midpoint_attitude() -> None:
    """A body spinning at 3 rad/s about Down with a constant 10 m/s^2 specific force along its x
    axis flies a circle: the exact velocity is `(f/w)(sin wT, 1 - cos wT, 0)`. The step must use
    the attitude half way through it (the rotation inside the step), not the one at its start:
    that one lags by half a step, a first-order error that does not average out."""
    f, w, dt, steps = 10.0, 3.0, 0.01, 100
    x = NominalState(np.zeros(3), np.zeros(3), np.array([1.0, 0, 0, 0]), np.zeros(3), np.zeros(3))
    for _ in range(steps):
        x = propagate_nominal(x, np.array([f, 0.0, 0.0]), np.array([0.0, 0.0, w]), dt, 0.0)
    T = dt * steps
    exact_v = (f / w) * np.array([np.sin(w * T), 1.0 - np.cos(w * T), 0.0])
    exact_p = (f / w**2) * np.array([1.0 - np.cos(w * T), w * T - np.sin(w * T), 0.0])
    np.testing.assert_allclose(x.velocity, exact_v, atol=3e-3)
    np.testing.assert_allclose(x.position, exact_p, atol=5e-3)


def test_prediction_grows_the_covariance() -> None:
    ekf = make_filter()
    before = np.diag(ekf.estimate().covariance).copy()
    ekf.predict(np.array([0.0, 0.0, -G0]), np.zeros(3), 0.01)
    assert np.all(np.diag(ekf.estimate().covariance) >= before - 1e-15)


def test_gravity_may_depend_on_height() -> None:
    ekf = make_filter(gravity=lambda height: 5.0)
    ekf.predict(np.zeros(3), np.zeros(3), 1.0)
    assert ekf.estimate().velocity[2] == pytest.approx(5.0)


def test_wrong_covariance_size_is_refused() -> None:
    with pytest.raises(ValueError, match="16x16"):
        ErrorStateEkf(
            np.array([1.0, 0, 0, 0]),
            np.eye(15),
            EkfNoise(0.1, 0.01, 0.0, 0.0),
            baro_bias=0.0,
        )


# --- Updates ------------------------------------------------------------------------------------


def test_baro_pulls_height_and_shrinks_its_spread() -> None:
    ekf = make_filter()
    std_before = ekf.estimate().std("position_d")
    assert ekf.update_baro(height=0.8, height_std=0.3)
    est = ekf.estimate()
    assert 0.0 < est.height < 0.8
    assert est.std("position_d") < std_before


def test_baro_lag_widens_the_noise_when_climbing() -> None:
    fast = make_filter(velocity=np.array([0.0, 0.0, -200.0]))
    still = make_filter()
    fast.update_baro(1.0, 0.3, lag_time=0.1)
    still.update_baro(1.0, 0.3, lag_time=0.1)
    assert (
        fast.estimate().innovations["baro"].covariance[0, 0]
        > (still.estimate().innovations["baro"].covariance[0, 0])
    )


def test_baro_bias_is_estimated_when_asked_for() -> None:
    noise = EkfNoise(0.05, 0.002, 1e-4, 1e-5, baro_bias_walk=0.01)
    P0 = diagonal_covariance(0.1, 0.1, 0.02, 0.05, 0.005, baro_bias_std=5.0)
    ekf = ErrorStateEkf(np.array([1.0, 0, 0, 0]), P0, noise, baro_bias=0.0)
    for _ in range(50):
        ekf.update_baro(height=4.0, height_std=0.2)  # truth: height 0, bias 4
    est = ekf.estimate()
    assert est.baro_bias is not None and est.baro_bias > 1.0
    assert est.covariance.shape == (16, 16)


def test_gps_position_and_velocity_pull_the_state() -> None:
    ekf = make_filter()
    verdicts = ekf.update_gps(
        np.array([1.0, -1.0, -2.0]), np.array([0.5, 0.0, -1.0]), 1.0, 1.5, 0.2
    )
    assert verdicts == (True, True)
    est = ekf.estimate()
    assert est.position[0] > 0.0 and est.position[2] < 0.0
    assert est.velocity[0] > 0.0 and est.velocity[2] < 0.0


def test_gps_lever_arm_is_seen_in_the_prediction() -> None:
    # Antenna 2 m ahead of the IMU; the rocket points north (level attitude), so the antenna
    # sits 2 m further north than the IMU. A fix there must not move the IMU position.
    ekf = make_filter()
    ekf.update_gps_position(np.array([2.0, 0.0, 0.0]), 1.0, 1.0, lever=np.array([2.0, 0.0, 0.0]))
    np.testing.assert_allclose(ekf.estimate().position, 0.0, atol=1e-12)


def test_gps_velocity_lever_arm_uses_the_body_rate() -> None:
    ekf = make_filter()
    ekf.predict(np.array([0.0, 0.0, -G0]), np.array([0.0, 0.0, 1.0]), 1e-6)
    # w = 1 rad/s about z, antenna 3 m ahead (body x): antenna velocity = w x l = 3 m/s along y.
    ekf.update_gps_velocity(np.array([0.0, 3.0, 0.0]), 0.1, lever=np.array([3.0, 0.0, 0.0]))
    np.testing.assert_allclose(ekf.estimate().velocity, 0.0, atol=1e-5)


def test_magnetometer_corrects_heading() -> None:
    P0 = diagonal_covariance(1.0, 0.5, 0.3, 0.05, 0.005)  # a loose attitude prior
    ekf = ErrorStateEkf(np.array([1.0, 0, 0, 0]), P0, EkfNoise(0.05, 0.002, 1e-4, 1e-5))
    field = np.array([20.0, 0.0, 40.0])
    true_yaw = 0.2
    measured = quat_to_dcm(quat_exp(np.array([0.0, 0.0, true_yaw]))).T @ field
    for _ in range(30):
        ekf.update_mag(measured, 0.5, field)
    # One field vector fixes only two attitude angles (the turn about the field itself is not
    # visible), so check that the estimate now explains the reading, not that yaw is exact.
    predicted = quat_to_dcm(ekf.nominal.attitude).T @ field
    np.testing.assert_allclose(predicted, measured, atol=0.05)


def test_zero_velocity_update_removes_a_velocity_error() -> None:
    ekf = make_filter(velocity=np.array([0.3, -0.2, 0.1]))
    ekf.update_zero_velocity(0.01)
    assert np.linalg.norm(ekf.estimate().velocity) < 0.05


# --- Gating and reset ---------------------------------------------------------------------------


def test_outlier_is_rejected_counted_and_changes_nothing() -> None:
    ekf = make_filter()
    before = ekf.estimate()
    assert not ekf.update_baro(height=500.0, height_std=0.3)
    after = ekf.estimate()
    np.testing.assert_array_equal(after.position, before.position)
    np.testing.assert_array_equal(after.covariance, before.covariance)
    assert ekf.rejected_count["baro"] == 1
    assert not after.innovations["baro"].accepted
    assert after.innovations["baro"].nis > 100.0


def test_gate_can_be_turned_off() -> None:
    ekf = make_filter(gate_probability=None)
    assert ekf.update_baro(height=500.0, height_std=0.3)


def test_covariance_stays_symmetric_and_positive_after_many_updates() -> None:
    ekf = make_filter()
    field = np.array([20.0, 0.0, 40.0])
    for _ in range(200):
        ekf.predict(np.array([0.1, 0.0, -G0]), np.array([0.0, 0.01, 0.02]), 0.01)
        ekf.update_baro(0.0, 0.2)
        ekf.update_mag(quat_to_dcm(ekf.nominal.attitude).T @ field, 0.5, field)
    P = ekf.estimate().covariance
    np.testing.assert_allclose(P, P.T, atol=1e-15)
    assert np.all(np.linalg.eigvalsh(P) > 0.0)
    assert np.linalg.norm(ekf.nominal.attitude) == pytest.approx(1.0)


def test_snapshot_restore_reproduces_the_run() -> None:
    ekf = make_filter()
    ekf.predict(np.array([0.2, 0.0, -G0]), np.array([0.0, 0.0, 0.1]), 0.01)
    saved = ekf.snapshot()
    ekf.predict(np.array([3.0, 0.0, -G0]), np.zeros(3), 0.01)
    first = ekf.estimate()
    ekf.restore(saved)
    ekf.predict(np.array([3.0, 0.0, -G0]), np.zeros(3), 0.01)
    second = ekf.estimate()
    np.testing.assert_array_equal(first.position, second.position)
    np.testing.assert_array_equal(first.covariance, second.covariance)


# --- Outputs ------------------------------------------------------------------------------------


def test_as_vertical_estimate_flips_down_to_up() -> None:
    ekf = make_filter(position=np.array([0.0, 0.0, -300.0]), velocity=np.array([0.0, 0.0, -80.0]))
    est = ekf.estimate()
    vertical = as_vertical_estimate(est)
    assert vertical.height == pytest.approx(300.0)
    assert vertical.speed == pytest.approx(80.0)
    assert vertical.height_std == pytest.approx(1.0)
    assert vertical.speed_std == pytest.approx(0.5)


def test_to_cg_moves_the_point_by_the_lever_arm() -> None:
    ekf = make_filter(position=np.array([10.0, 0.0, -100.0]))
    ekf.predict(np.array([0.0, 0.0, -G0]), np.array([0.0, 0.0, 2.0]), 1e-6)
    est = ekf.estimate()
    r = np.array([0.5, 0.0, 0.0])  # IMU 0.5 m ahead of the CG
    cg = to_cg(est, r)
    R = quat_to_dcm(est.attitude)
    np.testing.assert_allclose(cg.position, est.position - R @ r)
    # w = 2 rad/s about z: the IMU moves 1 m/s sideways relative to the CG.
    np.testing.assert_allclose(
        cg.velocity - est.velocity, -R @ np.array([0.0, 1.0, 0.0]), atol=1e-5
    )
    assert cg.covariance[0, 0] >= est.covariance[0, 0] - 1e-12


def test_to_cg_with_no_offset_is_the_identity() -> None:
    est = make_filter().estimate()
    cg = to_cg(est, np.zeros(3))
    np.testing.assert_allclose(cg.position, est.position)
    np.testing.assert_allclose(cg.covariance, est.covariance)


def test_estimate_properties() -> None:
    est = make_filter().estimate()
    assert est.std("velocity_n") == pytest.approx(0.5)
    np.testing.assert_allclose(est.euler_deg(), 0.0, atol=1e-12)


# --- Consistency --------------------------------------------------------------------------------


def run_synthetic_flight(seed: int) -> float:
    """Fly a made-up trajectory with simulated sensors; return the mean NEES over the flight."""
    rng = np.random.default_rng(seed)
    dt, steps = 0.01, 2000
    noise = EkfNoise(accel_noise=0.04, gyro_noise=0.003, accel_bias_walk=2e-4, gyro_bias_walk=2e-5)
    accel_bias_std, gyro_bias_std = 0.05, 0.005
    P0 = diagonal_covariance(0.5, 0.3, 0.02, accel_bias_std, gyro_bias_std)
    field = np.array([18.0, 2.0, 42.0])

    truth = NominalState(
        np.zeros(3),
        np.zeros(3),
        np.array([np.cos(0.2), 0.0, -np.sin(0.2), 0.0]),  # pitched up
        rng.normal(size=3) * accel_bias_std,
        rng.normal(size=3) * gyro_bias_std,
    )
    start_error = rng.multivariate_normal(np.zeros(15), P0)
    est_nominal = truth.inject(-start_error)
    ekf = ErrorStateEkf(
        est_nominal.attitude,
        P0,
        noise,
        position=est_nominal.position,
        velocity=est_nominal.velocity,
        accel_bias=est_nominal.accel_bias,
        gyro_bias=est_nominal.gyro_bias,
        gate_probability=1e-9,
    )

    nees = []
    for k in range(steps):
        t = k * dt
        f_true = np.array([25.0 * (t < 8.0) + 1.0, 0.8 * np.sin(t), -2.0])  # body specific force
        w_true = np.array([0.05, 0.15 * np.sin(0.7 * t), 0.1 * np.cos(0.5 * t)])
        f_read = f_true + truth.accel_bias + rng.normal(size=3) * noise.accel_noise / np.sqrt(dt)
        w_read = w_true + truth.gyro_bias + rng.normal(size=3) * noise.gyro_noise / np.sqrt(dt)

        truth = propagate_nominal(
            truth, f_true + truth.accel_bias, w_true + truth.gyro_bias, dt, G0
        )
        walk = np.concatenate(
            [rng.normal(size=3) * noise.accel_bias_walk, rng.normal(size=3) * noise.gyro_bias_walk]
        ) * np.sqrt(dt)
        truth = NominalState(
            truth.position,
            truth.velocity,
            truth.attitude,
            truth.accel_bias + walk[:3],
            truth.gyro_bias + walk[3:],
        )
        ekf.predict(f_read, w_read, dt)

        if k % 5 == 4:  # baro at 20 Hz
            ekf.update_baro(-truth.position[2] + rng.normal() * 0.3, 0.3)
        if k % 20 == 19:  # GPS at 5 Hz
            ekf.update_gps(
                truth.position + rng.normal(size=3) * np.array([1.0, 1.0, 1.5]),
                truth.velocity + rng.normal(size=3) * 0.2,
                1.0,
                1.5,
                0.2,
            )
        if k % 10 == 9:  # magnetometer at 10 Hz
            ekf.update_mag(truth.dcm.T @ field + rng.normal(size=3) * 0.5, 0.5, field)

        if k % 20 == 0:
            e = error_state(truth, ekf.nominal)
            nees.append(float(e @ np.linalg.solve(ekf.estimate().covariance, e)))
    return float(np.mean(nees))


def test_filter_is_consistent_on_a_synthetic_flight() -> None:
    """The mean NEES of a consistent 15-state filter is 15. Averaged over seeds the bounds are
    wide enough not to flake and tight enough to catch a wrong Jacobian or an unscaled Q."""
    mean_nees = np.mean([run_synthetic_flight(seed) for seed in range(3)])
    assert 8.0 < mean_nees < 24.0, mean_nees
