"""The height / speed / accelerometer-bias filter against simulated flights."""

from __future__ import annotations

import numpy as np

from rocket_physics.estimation.kalman import Gaussian
from rocket_physics.estimation.vertical import VerticalFilter

DT = 0.05
ACC_STD = 0.3  # m/s^2
BARO_STD = 2.0  # m


def _coast(seed: int, steps: int, bias: float):
    """A coast with a wobbling deceleration. Returns the true height and speed, and what the
    accelerometer (true acceleration + `bias` + noise) and the barometer read, at every step."""
    rng = np.random.default_rng(seed)
    t = np.arange(steps) * DT
    a = -4.0 + 3.0 * np.sin(0.7 * t)
    v = np.concatenate([[0.0], np.cumsum(a * DT)])
    h = np.concatenate([[0.0], np.cumsum(v[:-1] * DT + a * DT**2 / 2)])
    accel = a + bias + ACC_STD * rng.standard_normal(steps)
    baro = h[1:] + BARO_STD * rng.standard_normal(steps)
    return h[1:], v[1:], accel, baro


def test_a_matched_model_is_consistent() -> None:
    """The normalised squared error `e' P^-1 e` averages to the state dimension, 3."""
    bias_std, prior, a_true = 0.5, 0.5, -5.0
    scores = []
    for seed in range(200):
        rng = np.random.default_rng(1000 + seed)
        truth = np.array([prior, prior, bias_std]) * rng.standard_normal(3)  # h, v, b
        filt = VerticalFilter(ACC_STD, bias_std, height_std=prior, speed_std=prior)
        for _ in range(100):
            filt.predict(a_true + truth[2] + ACC_STD * rng.standard_normal(), DT)
            truth[0] += truth[1] * DT + a_true * DT**2 / 2
            truth[1] += a_true * DT
            filt.update_height(truth[0] + BARO_STD * rng.standard_normal(), BARO_STD)
        error = truth - filt.state.mean
        scores.append(error @ np.linalg.solve(filt.state.cov, error))
    assert 2.5 < np.mean(scores) < 3.5


def test_without_noise_the_filter_follows_constant_acceleration_exactly() -> None:
    filt = VerticalFilter(0.0, 0.0, height_std=0.0, speed_std=0.0)
    filt.state = Gaussian(np.array([10.0, 40.0, 0.0]), np.zeros((3, 3)))
    for _ in range(40):
        filt.predict(-9.0, DT)
    est = filt.estimate(2.0)
    assert abs(est.height - (10.0 + 40.0 * 2.0 - 9.0 * 2.0**2 / 2)) < 1e-9
    assert abs(est.speed - (40.0 - 9.0 * 2.0)) < 1e-9


def test_a_constant_accelerometer_bias_is_found() -> None:
    _, _, accel, baro = _coast(3, 600, bias=0.3)
    filt = VerticalFilter(ACC_STD, bias_std=1.0)
    for a, z in zip(accel, baro):
        filt.predict(a, DT)
        filt.update_height(z, BARO_STD)
    bias, bias_std = filt.state.mean[2], np.sqrt(filt.state.cov[2, 2])
    assert abs(bias - 0.3) < 3 * bias_std
    assert bias_std < 0.1  # far tighter than the prior of 1.0


def test_fused_speed_beats_integrating_the_accelerometer_and_differencing_the_barometer() -> None:
    _, v, accel, baro = _coast(11, 400, bias=0.3)
    filt = VerticalFilter(ACC_STD, bias_std=1.0)
    fused = np.empty_like(v)
    for k, (a, z) in enumerate(zip(accel, baro)):
        filt.predict(a, DT)
        filt.update_height(z, BARO_STD)
        fused[k] = filt.estimate((k + 1) * DT).speed

    integrated = np.cumsum(accel * DT)
    differenced = np.diff(baro, prepend=0.0) / DT

    def rms(speed: np.ndarray) -> float:
        return float(np.sqrt(np.mean((speed[50:] - v[50:]) ** 2)))

    assert rms(fused) < rms(integrated)
    assert rms(fused) < rms(differenced)


def test_estimate_reports_the_spread_of_height_and_speed() -> None:
    filt = VerticalFilter(0.3, 0.5, height_std=2.0, speed_std=3.0)
    est = filt.estimate(1.5)
    assert (est.time, est.height, est.speed) == (1.5, 0.0, 0.0)
    assert (est.height_std, est.speed_std) == (2.0, 3.0)
