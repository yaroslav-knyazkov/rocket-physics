"""Sensors: the noise model `y = x + b + sigma n` and what an accelerometer senses."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.config.sensors import SensorSpec
from rocket_physics.errors import ConfigError
from rocket_physics.models.protocols import SensorModel
from rocket_physics.models.sensors.noisy import NoisySensor, sensor_rng
from rocket_physics.models.sensors.quantities import axial, specific_force

G0 = 9.80665


def test_zero_spec_returns_the_true_value_exactly() -> None:
    sensor = NoisySensor(SensorSpec(), sensor_rng(1, "baro"), shape=(3,))
    x = np.array([0.1, -2.5, 1e5])
    assert np.array_equal(sensor.measure(x), x)


def test_noisy_sensor_fits_the_sensor_protocol() -> None:
    assert isinstance(NoisySensor(SensorSpec(), sensor_rng(1, "a")), SensorModel)


def test_many_readings_have_the_given_mean_and_spread() -> None:
    n, sigma, bias = 100_000, 0.5, 0.3
    sensor = NoisySensor(SensorSpec(noise_std=sigma, bias=bias), sensor_rng(7, "accel"))
    y = np.array([sensor.measure(np.array(2.0)) for _ in range(n)])
    assert abs(y.mean() - (2.0 + bias)) < 5 * sigma / np.sqrt(n)
    assert abs(y.std() - sigma) < 5 * sigma / np.sqrt(2 * n)


def test_bias_is_drawn_once_with_the_given_spread() -> None:
    biases = [
        NoisySensor(SensorSpec(bias=1.0, bias_std=0.2), sensor_rng(s, "b")).bias
        for s in range(2000)
    ]
    assert abs(np.mean(biases) - 1.0) < 5 * 0.2 / np.sqrt(2000)
    assert abs(np.std(biases) - 0.2) < 5 * 0.2 / np.sqrt(4000)
    sensor = NoisySensor(SensorSpec(bias=1.0, bias_std=0.2), sensor_rng(3, "b"))
    # without noise every reading shows the same bias
    assert sensor.measure(np.array(0.0)) == sensor.bias
    assert sensor.measure(np.array(0.0)) == sensor.bias


def test_same_seed_and_name_repeat_other_names_differ() -> None:
    spec = SensorSpec(noise_std=1.0)

    def readings(seed: int, name: str) -> np.ndarray:
        sensor = NoisySensor(spec, sensor_rng(seed, name))
        return np.array([sensor.measure(np.array(0.0)) for _ in range(5000)])

    assert np.array_equal(readings(4, "gyro"), readings(4, "gyro"))
    assert abs(np.corrcoef(readings(4, "gyro"), readings(4, "baro"))[0, 1]) < 5 / np.sqrt(5000)


def test_a_vector_sensor_has_one_bias_per_axis() -> None:
    sensor = NoisySensor(SensorSpec(bias_std=1.0), sensor_rng(2, "gyro"), shape=(3,))
    assert sensor.bias.shape == (3,)
    assert np.allclose(sensor.measure(np.zeros(3)), sensor.bias)


def test_quantised_readings_are_multiples_within_half_a_step() -> None:
    r = 0.25
    noisy = NoisySensor(SensorSpec(noise_std=1.0), sensor_rng(5, "q"))
    coarse = NoisySensor(SensorSpec(noise_std=1.0, resolution=r), sensor_rng(5, "q"))
    for _ in range(200):
        x = np.array(3.3)
        fine, y = noisy.measure(x), coarse.measure(x)
        assert y / r == pytest.approx(round(float(y / r)), abs=1e-12)
        assert abs(y - fine) <= r / 2 + 1e-12


@pytest.mark.parametrize(
    "field, value",
    [("noise_std", -1.0), ("bias_std", -1.0), ("resolution", -0.1), ("noise_std", float("nan"))],
)
def test_spec_rejects_negative_or_non_finite_values(field: str, value: float) -> None:
    with pytest.raises(ConfigError):
        SensorSpec.validate({field: value})


def test_spec_rejects_a_zero_sample_rate_but_allows_none() -> None:
    assert SensorSpec().sample_rate_hz is None
    with pytest.raises(ConfigError):
        SensorSpec.validate({"sample_rate_hz": 0.0})


def test_specific_force_at_rest_is_minus_gravity_in_ned_and_plus_g_on_the_axis() -> None:
    down = np.array([0.0, 0.0, G0])
    f = specific_force(np.zeros(3), down)
    assert np.array_equal(f, [0.0, 0.0, -G0])
    up_axis = np.array([0.0, 0.0, -1.0])  # rocket forward axis pointing up
    assert axial(f, up_axis) == pytest.approx(G0)


def test_free_fall_reads_zero() -> None:
    down = np.array([0.0, 0.0, G0])
    assert np.array_equal(specific_force(down, down), np.zeros(3))


@pytest.mark.parametrize("tilt_deg", [0.0, 30.0, 85.0])
def test_thrust_in_vacuum_reads_thrust_over_mass_at_any_tilt(tilt_deg: float) -> None:
    down = np.array([0.0, 0.0, G0])
    tilt = np.radians(tilt_deg)
    axis = np.array([np.sin(tilt), 0.0, -np.cos(tilt)])  # tilted away from up
    thrust, mass = 500.0, 20.0
    acceleration = thrust / mass * axis + down  # a = T/m x_r + g
    assert axial(specific_force(acceleration, down), axis) == pytest.approx(thrust / mass)


def test_vectors_may_have_leading_axes() -> None:
    a = np.zeros((4, 3))
    f = specific_force(a, np.array([0.0, 0.0, G0]))
    assert f.shape == (4, 3)
    assert axial(f, np.array([1.0, 0.0, 0.0])).shape == (4,)
