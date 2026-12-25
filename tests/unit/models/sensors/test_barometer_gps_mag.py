"""Barometer, GPS, magnetometer and the truth helpers they use."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.config.avionics import (
    BarometerSpec,
    GpsSpec,
    MagneticField,
    MagnetometerSpec,
    PortErrorTable,
)
from rocket_physics.errors import ConfigError
from rocket_physics.models.sensors.barometer import Barometer
from rocket_physics.models.sensors.gps import Gps
from rocket_physics.models.sensors.magnetometer import Magnetometer
from rocket_physics.models.sensors.noisy import sensor_rng
from rocket_physics.models.sensors.quantities import (
    field_in_body,
    field_ned,
    lever_arm_acceleration,
    specific_force_body,
)

G = np.array([0.0, 0.0, 9.80665])
EYE = np.eye(3)


# -- truth helpers -------------------------------------------------------------------------


def test_lever_arm_term_at_a_known_spin_is_centripetal() -> None:
    omega = np.array([2.0, 0.0, 0.0])  # roll about x
    arm = np.array([0.0, 0.3, 0.0])
    assert np.allclose(lever_arm_acceleration(omega, np.zeros(3), arm), [0.0, -4.0 * 0.3, 0.0])


def test_lever_arm_includes_the_angular_acceleration() -> None:
    alpha = np.array([0.0, 0.0, 5.0])
    arm = np.array([0.4, 0.0, 0.0])
    assert np.allclose(lever_arm_acceleration(np.zeros(3), alpha, arm), [0.0, 2.0, 0.0])


@pytest.mark.parametrize("pitch_deg", [90.0, 85.0, 60.0])
def test_accelerometer_reads_plus_g_along_up_at_rest(pitch_deg: float) -> None:
    p = np.radians(pitch_deg)
    # body x (nose) points at elevation `pitch`; NED up is -z
    x_axis = np.array([np.cos(p), 0.0, -np.sin(p)])
    y_axis = np.array([0.0, 1.0, 0.0])
    rot = np.column_stack([x_axis, y_axis, np.cross(x_axis, y_axis)])
    f = specific_force_body(rot, np.zeros(3), G, np.zeros(3), np.zeros(3), np.zeros(3))
    assert f[0] == pytest.approx(9.80665 * np.sin(p))
    assert np.linalg.norm(f) == pytest.approx(9.80665)


def test_field_in_body_is_the_inverse_rotation_of_the_ned_field() -> None:
    m = field_ned(50.0, 60.0, 10.0)
    assert np.linalg.norm(m) == pytest.approx(50.0)
    assert m[2] == pytest.approx(50.0 * np.sin(np.radians(60.0)))
    rot = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    assert np.allclose(rot @ field_in_body(rot, m), m)


# -- barometer -----------------------------------------------------------------------------


def baro(seed: int = 1, **fields: object) -> Barometer:
    return Barometer(BarometerSpec(sample_rate_hz=50.0, **fields), sensor_rng(seed, "barometer"))


def test_barometer_zero_spec_is_exact_and_noise_has_the_given_std() -> None:
    assert baro().measure(90_000.0) == 90_000.0
    sensor = baro(noise_std=1.2)
    y = np.array([sensor.measure(90_000.0) for _ in range(50_000)])
    assert y.std() == pytest.approx(1.2, rel=0.03)
    assert y.mean() == pytest.approx(90_000.0, abs=0.05)


def test_barometer_reads_isa_pressure_at_altitude() -> None:
    assert baro().measure_at_altitude(0.0) == pytest.approx(101_325.0)
    assert baro().measure_at_altitude(1000.0) == pytest.approx(89_874.6, rel=1e-4)


def test_barometer_lag_is_first_order() -> None:
    sensor = baro(lag=0.5)
    sensor.measure(100_000.0)  # initialise at the first value
    reading = [sensor.measure(99_000.0) for _ in range(25)]  # 25 * 0.02 s = 0.5 s = one tau
    assert reading[-1] == pytest.approx(100_000.0 - 1000.0 * (1 - np.exp(-1.0)), rel=1e-4)


def test_barometer_port_error_scales_with_dynamic_pressure() -> None:
    table = PortErrorTable(mach=[0.0, 1.0], c_p=[0.0, 0.1])
    sensor = baro(port_error=table)
    assert sensor.measure(90_000.0, dynamic_pressure=2000.0, mach=0.5) == pytest.approx(90_100.0)


def test_barometer_quantisation_and_range() -> None:
    sensor = baro(resolution=10.0, range_max=100_000.0)
    assert sensor.measure(90_004.0) == 90_000.0
    assert sensor.measure(120_000.0) == 100_000.0
    assert sensor.saturated


def test_barometer_port_table_must_be_increasing() -> None:
    with pytest.raises(ConfigError):
        BarometerSpec.validate(
            {"sample_rate_hz": 50, "port_error": {"mach": [1.0, 0.5], "c_p": [0.0, 0.0]}}
        )


# -- GPS -----------------------------------------------------------------------------------


def gps(seed: int = 1, **fields: object) -> Gps:
    return Gps(GpsSpec(sample_rate_hz=10.0, **fields), sensor_rng(seed, "gps"))


def fix(sensor: Gps, t: float, f_norm: float = 10.0, v: float = 100.0, **kw: object):
    args = dict(
        position=np.array([1.0, 2.0, -300.0]),
        velocity=np.array([0.0, 0.0, -v]),
        body_to_ned=EYE,
        omega=np.zeros(3),
        arm=np.zeros(3),
    )
    args.update(kw)
    return sensor.measure(t, specific_force_norm=f_norm, **args)  # type: ignore[arg-type]


def test_gps_zero_spec_returns_the_state_of_its_time() -> None:
    out = fix(gps(), 3.0)
    assert out.valid and out.time == 3.0
    assert np.array_equal(out.position, [1.0, 2.0, -300.0])
    assert np.array_equal(out.velocity, [0.0, 0.0, -100.0])


def test_gps_antenna_lever_arm_adds_offset_and_spin_velocity() -> None:
    out = fix(gps(), 0.0, omega=np.array([0.0, 0.0, 2.0]), arm=np.array([0.5, 0.0, 0.0]))
    assert np.allclose(out.position, [1.5, 2.0, -300.0])
    assert np.allclose(out.velocity, [0.0, 1.0, -100.0])  # omega x arm = (0, 1, 0)


def test_gps_noise_has_horizontal_and_vertical_sigma() -> None:
    sensor = gps(sigma_horizontal=1.5, sigma_vertical=3.0, sigma_velocity=0.05)
    p = np.array([fix(sensor, i * 0.1).position for i in range(30_000)])
    assert p[:, 0].std() == pytest.approx(1.5, rel=0.03)
    assert p[:, 2].std() == pytest.approx(3.0, rel=0.03)


def test_gps_loses_the_fix_above_the_limit_and_returns_after_reacquire() -> None:
    sensor = gps(max_acceleration_g=4.0, reacquire=1.0)
    assert fix(sensor, 0.0, f_norm=30.0).valid
    assert not fix(sensor, 1.0, f_norm=50.0).valid  # 5 g
    assert not fix(sensor, 1.5, f_norm=10.0).valid  # condition clear, still reacquiring
    back = fix(sensor, 2.0, f_norm=10.0)
    assert back.valid
    assert not fix(sensor, 2.1, v=600.0).valid  # speed limit
    assert np.isnan(fix(sensor, 2.2, v=600.0).position).all()


def test_gps_loss_does_not_shift_later_noise() -> None:
    a, b = gps(sigma_horizontal=1.0), gps(sigma_horizontal=1.0)
    fix(a, 0.0, f_norm=100.0)  # a is blocked, b is not
    fix(b, 0.0)
    assert np.array_equal(fix(a, 5.0).position, fix(b, 5.0).position)


def test_gps_correlated_position_error_is_stationary() -> None:
    sensor = gps(position_gm_std=2.0, position_gm_tau=10.0)
    e = np.array([fix(sensor, i * 0.1).position[0] - 1.0 for i in range(60_000)])
    assert e.std() == pytest.approx(2.0, rel=0.15)


# -- magnetometer --------------------------------------------------------------------------

FIELD = MagneticField(total_uT=47.0, inclination_deg=60.0, declination_deg=1.0)


def mag(seed: int = 1, **fields: object) -> Magnetometer:
    spec = MagnetometerSpec(sample_rate_hz=20.0, field=FIELD, **fields)
    return Magnetometer(spec, sensor_rng(seed, "magnetometer"))


def test_magnetometer_zero_spec_reads_the_rotated_field() -> None:
    rot = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    y = mag().measure(rot)
    assert np.allclose(y, field_in_body(rot, field_ned(47.0, 60.0, 1.0)))
    assert np.linalg.norm(y) == pytest.approx(47.0)


def test_magnetometer_noise_hard_iron_and_burn_bias() -> None:
    sensor = mag(noise_std=0.6, burn_bias=2.0)
    y = np.array([sensor.measure(EYE, burning=False) for _ in range(20_000)])
    assert (y - field_ned(47.0, 60.0, 1.0)).std() == pytest.approx(0.6, rel=0.03)
    quiet = mag(burn_bias=2.0)
    assert np.allclose(quiet.measure(EYE, burning=True) - quiet.measure(EYE), 2.0)


def test_magnetometer_hard_iron_is_a_fixed_offset_and_range_saturates() -> None:
    sensor = mag(hard_iron_std=1.0, range=30.0)
    first = sensor.measure(EYE)
    assert np.array_equal(first, sensor.measure(EYE))
    assert sensor.saturated[2] and first[2] == 30.0  # |Bz| = 40.7 uT is above the range
