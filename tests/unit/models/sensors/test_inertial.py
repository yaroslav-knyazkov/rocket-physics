"""Inertial sensor error model: statistics, matrices, saturation, reproducibility."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.config.avionics import (
    InertialSensorSpec,
    deg_per_s_per_root_hz,
    micro_g_per_root_hz,
)
from rocket_physics.errors import ConfigError
from rocket_physics.models.sensors.inertial import InertialSensor
from rocket_physics.models.sensors.noisy import sensor_rng

RATE = 100.0
DT = 1.0 / RATE


def make(seed: int = 1, name: str = "imu.accelerometer", **fields: object) -> InertialSensor:
    spec = InertialSensorSpec(sample_rate_hz=RATE, **fields)
    return InertialSensor(spec, sensor_rng(seed, name))


def run(sensor: InertialSensor, n: int, x: np.ndarray | None = None) -> np.ndarray:
    x = np.zeros(3) if x is None else x
    return np.array([sensor.measure(x) for _ in range(n)])


def test_zero_spec_is_the_identity() -> None:
    x = np.array([1.0, -2.0, 3.0])
    assert np.array_equal(make().measure(x), x)


def test_noise_enabled_false_returns_the_truth_even_with_errors_set() -> None:
    sensor = make(noise_density=1.0, bias=5.0, noise_enabled=False)
    x = np.array([1.0, 2.0, 3.0])
    assert np.array_equal(sensor.measure(x), x)


def test_white_noise_has_density_over_root_dt() -> None:
    n, density = 50_000, 0.02
    y = run(make(noise_density=density), n)
    sigma = density / np.sqrt(DT)
    assert np.all(np.abs(y.mean(axis=0)) < 5 * sigma / np.sqrt(n))
    assert np.all(np.abs(y.std(axis=0) / sigma - 1) < 5 / np.sqrt(2 * n))


def test_burn_density_adds_only_while_burning() -> None:
    sensor = make(noise_density=0.0, noise_density_burn=0.05)
    quiet = np.array([sensor.measure(np.zeros(3), burning=False) for _ in range(500)])
    loud = np.array([sensor.measure(np.zeros(3), burning=True) for _ in range(5000)])
    assert np.all(quiet == 0.0)
    assert loud.std() == pytest.approx(0.05 / np.sqrt(DT), rel=0.05)


def test_turn_on_bias_is_constant_and_drawn_from_bias_std() -> None:
    sensor = make(bias=0.1, bias_std=0.2)
    assert np.array_equal(sensor.measure(np.zeros(3)), sensor.measure(np.zeros(3)))
    draws = np.array([make(seed=s, bias=0.1, bias_std=0.2).turn_on_bias for s in range(2000)])
    assert draws.mean() == pytest.approx(0.1, abs=0.02)
    assert draws.std() == pytest.approx(0.2, rel=0.05)


def test_gauss_markov_autocorrelation_follows_the_time_constant() -> None:
    tau, std, n = 2.0, 0.5, 60_000
    b = run(make(gm_std=std, gm_tau=tau), n)[:, 0]
    assert b.std() == pytest.approx(std, rel=0.1)
    lag = int(tau / DT)
    rho = np.corrcoef(b[:-lag], b[lag:])[0, 1]
    assert rho == pytest.approx(np.exp(-1.0), abs=0.08)


def test_random_walk_variance_grows_linearly() -> None:
    k, steps, runs = 0.01, 100, 800
    ends = np.array([run(make(seed=s, rate_random_walk=k), steps)[-1, 0] for s in range(runs)])
    assert ends.std() == pytest.approx(k * np.sqrt(steps * DT), rel=0.1)


def test_white_noise_allan_deviation_slope_is_minus_half() -> None:
    y = run(make(noise_density=0.05), 100_000)[:, 0]

    def allan(m: int) -> float:
        means = y[: len(y) // m * m].reshape(-1, m).mean(axis=1)
        return float(np.sqrt(0.5 * np.mean(np.diff(means) ** 2)))

    slope = np.log(allan(1000) / allan(10)) / np.log(100.0)
    assert slope == pytest.approx(-0.5, abs=0.05)


def test_scale_factor_and_misalignment_matrix_is_applied() -> None:
    sensor = make(scale_factor_std=0.01, misalignment_std=0.002)
    x = np.array([1.0, 2.0, 3.0])
    assert np.allclose(sensor.measure(x), sensor.matrix @ x)
    assert not np.allclose(sensor.matrix, np.eye(3))
    assert np.abs(sensor.matrix - np.eye(3)).max() < 0.05


def test_quantisation_and_saturation_are_per_axis_and_flagged() -> None:
    sensor = make(resolution=0.5, range=10.0)
    y = sensor.measure(np.array([0.74, 12.0, -30.0]))
    assert np.array_equal(y, [0.5, 10.0, -10.0])
    assert sensor.saturated.tolist() == [False, True, True]


def test_same_seed_and_name_give_the_same_stream_other_name_differs() -> None:
    a = run(make(noise_density=1.0), 5)
    assert np.array_equal(a, run(make(noise_density=1.0), 5))
    assert not np.array_equal(a, run(make(name="imu.gyro", noise_density=1.0), 5))


def test_readings_do_not_depend_on_how_often_the_truth_is_stepped() -> None:
    # The sensor is only called once per reading; the truth between readings is irrelevant.
    a, b = make(noise_density=1.0), make(noise_density=1.0)
    for _ in range(3):
        a.measure(np.zeros(3))
        b.measure(np.zeros(3))
    assert np.array_equal(a.measure(np.ones(3)), b.measure(np.ones(3)))


def test_datasheet_unit_helpers_and_spec_validation() -> None:
    assert micro_g_per_root_hz(150.0) == pytest.approx(1.47e-3, rel=0.01)
    assert deg_per_s_per_root_hz(180.0) == pytest.approx(np.pi)
    with pytest.raises(ConfigError):
        InertialSensorSpec.validate({"sample_rate_hz": 100, "noise": 1.0})
    with pytest.raises(ConfigError):
        InertialSensorSpec.validate({"sample_rate_hz": 0})
