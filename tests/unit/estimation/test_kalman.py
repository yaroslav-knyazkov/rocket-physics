"""The linear Kalman filter: scalar closed forms, exact motion, and the Joseph form."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.estimation.kalman import Gaussian, predict, update


def test_scalar_constant_gives_the_precision_weighted_mean_and_variance() -> None:
    prior_mean, prior_var, noise_var = 4.0, 9.0, 0.5
    readings = np.array([1.2, 0.8, 1.1, 0.9, 1.0])
    state = Gaussian(np.array([prior_mean]), np.array([[prior_var]]))
    one = np.eye(1)
    for z in readings:
        state = update(state, np.array([z]), one, np.array([[noise_var]]))
    n = len(readings)
    precision = 1 / prior_var + n / noise_var
    assert state.cov[0, 0] == pytest.approx(1 / precision, rel=1e-12)
    assert state.mean[0] == pytest.approx(
        (prior_mean / prior_var + readings.sum() / noise_var) / precision, rel=1e-12
    )


def test_predict_without_noise_is_constant_acceleration_motion() -> None:
    dt, h0, v0, a = 0.1, 3.0, 50.0, -9.0
    F = np.array([[1.0, dt], [0.0, 1.0]])
    G = np.array([dt**2 / 2, dt])
    state = Gaussian(np.array([h0, v0]), np.zeros((2, 2)))
    for _ in range(20):
        state = predict(state, F, np.zeros((2, 2)), known_input=G * a)
    t = 20 * dt
    assert state.mean == pytest.approx([h0 + v0 * t + a * t**2 / 2, v0 + a * t], rel=1e-12)


def test_predict_grows_the_covariance() -> None:
    F = np.array([[1.0, 1.0], [0.0, 1.0]])
    state = predict(Gaussian(np.zeros(2), np.eye(2)), F, 0.1 * np.eye(2))
    assert state.cov == pytest.approx(F @ F.T + 0.1 * np.eye(2))


def test_joseph_form_keeps_the_covariance_symmetric_and_non_negative() -> None:
    dt = 0.05
    F = np.array([[1.0, dt, -(dt**2) / 2], [0.0, 1.0, -dt], [0.0, 0.0, 1.0]])
    Q = 1e-6 * np.eye(3)
    H = np.array([[1.0, 0.0, 0.0]])
    R = np.array([[1e-12]])
    state = Gaussian(np.zeros(3), np.diag([1.0, 1.0, 0.1]))
    for _ in range(10_000):
        state = update(predict(state, F, Q), np.array([0.0]), H, R)
    scale = np.abs(state.cov).max()
    assert np.abs(state.cov - state.cov.T).max() <= 1e-12 * scale
    assert np.linalg.eigvalsh((state.cov + state.cov.T) / 2).min() >= -1e-12 * scale
