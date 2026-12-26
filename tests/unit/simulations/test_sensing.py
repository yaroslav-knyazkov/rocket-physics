"""`Sensing`: the true values behind the IMU, barometer, GPS and magnetometer for every model
(architecture-dof-ekf §7.1, §7.2), and the readings the error models make of them."""

from __future__ import annotations

import numpy as np
import pytest
from flight_helpers import FlatGravity, G

from rocket_physics.config.avionics import (
    AvionicsSpec,
    BarometerSpec,
    BodyPoint,
    GpsSpec,
    ImuSpec,
    InertialSensorSpec,
    MagneticField,
    MagnetometerSpec,
)
from rocket_physics.dynamics.attitude import rotation_matrix
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.dynamics.models import Planar, PointMass, SixDof
from rocket_physics.dynamics.rail import rail_attitude, rail_plane_normal
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.dynamics.zero_roll import zero_roll_axes
from rocket_physics.errors import ConfigError
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.sensors.quantities import field_in_body, field_ned
from rocket_physics.simulations.avionics.sensing import Sensing
from rocket_physics.simulations.march import StepStart
from rocket_physics.types.frames import LaunchFrame

X_CG, X_IMU, X_ANTENNA = 1.0, 0.4, 0.2
ARM = X_CG - X_IMU  # CG -> IMU along the body x axis (towards the nose)
RAIL = rail_direction_ned(80.0, 30.0)
NORMAL = rail_plane_normal(30.0)
FIELD = MagneticField(total_uT=50.0, inclination_deg=60.0, declination_deg=5.0)


def _inertial(noisy: bool, **kw: float) -> InertialSensorSpec:
    return InertialSensorSpec(sample_rate_hz=100.0, noise_enabled=noisy, **kw)


def _spec(noisy: bool = False) -> AvionicsSpec:
    return AvionicsSpec(
        imu=ImuSpec(
            station=X_IMU,
            accelerometer=_inertial(noisy, noise_density=1e-2, bias_std=0.05),
            gyro=_inertial(noisy, noise_density=1e-3, bias_std=0.01),
        ),
        barometer=BarometerSpec(sample_rate_hz=50.0, noise_enabled=noisy, noise_std=5.0),
        gps=GpsSpec(
            sample_rate_hz=10.0,
            noise_enabled=noisy,
            sigma_horizontal=1.0,
            sigma_vertical=2.0,
            sigma_velocity=0.1,
            antenna=BodyPoint(station=X_ANTENNA),
        ),
        magnetometer=MagnetometerSpec(
            sample_rate_hz=50.0, noise_enabled=noisy, noise_std=0.2, field=FIELD
        ),
    )


def _sensing(dynamics: object, spec: AvionicsSpec | None = None, seed: int = 7, **kw: object):
    frame = LaunchFrame(earth="flat", latitude=39.0, elevation=0.0)
    return Sensing(
        _spec() if spec is None else spec,
        seed,
        dynamics,  # type: ignore[arg-type]
        Surroundings(frame, FlatGravity(), None),
        Isa(IsaConfig()),
        RAIL,
        lambda mass: np.full_like(mass, X_CG),
        **kw,  # type: ignore[arg-type]
    )


def _start(n_state: int, on_rail: bool = False, t: float = 1.0, **columns: object) -> StepStart:
    y, dy = np.zeros((1, n_state)), np.zeros((1, n_state))
    y[0, 6] = 5.0
    for name, (state, rate) in columns.items():  # name -> (state values, rate values)
        index = {"pos": 0, "vel": 3, "quat": 7, "omega": 11}[name]
        size = 4 if name == "quat" else 3
        y[0, index : index + size] = state  # type: ignore[misc]
        dy[0, index : index + size] = rate  # type: ignore[misc]
    return StepStart(t, y, np.array([on_rail]), lambda: dy)


# -- the truth ------------------------------------------------------------------------------------


def test_a_point_mass_on_the_rail_reads_gravity_along_the_rail_and_no_rotation() -> None:
    sensing = _sensing(PointMass())
    start = _start(7, on_rail=True, t=0.0)
    reading = sensing.imu(sensing.truth(start))
    expected_x = G * np.sin(np.radians(80.0))  # -g . x_b, with x_b pointing up the rail
    assert reading.accelerometer[0] == pytest.approx(expected_x)
    assert reading.accelerometer[1] == pytest.approx(0.0, abs=1e-12)  # y_b is horizontal
    assert np.linalg.norm(reading.accelerometer) == pytest.approx(G)  # at rest: -g
    np.testing.assert_array_equal(reading.gyro, 0.0)


def test_a_point_mass_in_flight_feels_only_the_axial_acceleration_plus_the_lever_arm() -> None:
    velocity = np.array([30.0, 5.0, -150.0])
    acceleration = np.array([-2.0, 0.5, -30.0])
    sensing = _sensing(PointMass())
    truth = sensing.truth(_start(7, vel=(velocity, acceleration)))
    force, omega = sensing.imu_truth(truth)
    frame = zero_roll_axes(velocity[np.newaxis], RAIL[np.newaxis])[0]
    rate = truth.omega
    arm = np.array([ARM, 0.0, 0.0])
    expected = frame.T @ (acceleration - np.array([0.0, 0.0, G])) + np.cross(
        rate, np.cross(rate, arm)
    )  # no angular acceleration for the point mass
    np.testing.assert_allclose(force, expected)
    np.testing.assert_array_equal(omega, rate)
    assert np.linalg.norm(rate) > 0.0


@pytest.mark.parametrize("model", [Planar(None, NORMAL), SixDof(None, NORMAL)])  # type: ignore[arg-type]
def test_a_rigid_body_senses_the_lever_arm_acceleration(model: object) -> None:
    """Level rocket (x north, y east, z down): `a x r` and the centripetal term at the IMU."""
    w, alpha_y = 0.8, 3.0
    start = _start(
        14,
        quat=([1.0, 0.0, 0.0, 0.0], 0.0),
        omega=([0.0, w, 0.0], [0.0, alpha_y, 0.0]),
        vel=([50.0, 0.0, 0.0], [4.0, 0.0, -1.0]),
    )
    sensing = _sensing(model)
    force, omega = sensing.imu_truth(sensing.truth(start))
    expected = np.array([4.0 - w * w * ARM, 0.0, -1.0 - G - alpha_y * ARM])
    np.testing.assert_allclose(force, expected, atol=1e-12)
    np.testing.assert_allclose(omega, [0.0, w, 0.0])


def test_the_truth_follows_the_cg_as_the_mass_state_burns() -> None:
    stations = {5.0: 1.0, 4.0: 1.2}
    frame = LaunchFrame(earth="flat", latitude=39.0, elevation=0.0)
    sensing = Sensing(
        _spec(),
        1,
        PointMass(),
        Surroundings(frame, FlatGravity(), None),
        Isa(IsaConfig()),
        RAIL,
        lambda mass: np.array([stations[float(m)] for m in mass]),
    )
    start = _start(7, on_rail=True)
    assert sensing.truth(start).x_cg == 1.0
    start.y[0, 6] = 4.0
    assert sensing.truth(start).x_cg == 1.2


def test_a_released_rigid_body_follows_the_zero_roll_frame() -> None:
    velocity = np.array([10.0, 0.0, 40.0])
    start = _start(
        14,
        quat=([1.0, 0.0, 0.0, 0.0], 0.0),
        vel=(velocity, [0.0, 0.0, 0.0]),
    )
    released = _sensing(Planar(None, NORMAL), released=lambda: True)  # type: ignore[arg-type]
    free = _sensing(Planar(None, NORMAL))  # type: ignore[arg-type]
    np.testing.assert_allclose(
        released.truth(start).body_to_ned, zero_roll_axes(velocity[np.newaxis], RAIL[np.newaxis])[0]
    )
    np.testing.assert_allclose(free.truth(start).body_to_ned, np.eye(3), atol=1e-12)


def test_the_truth_uses_the_air_velocity_for_the_zero_roll_frame() -> None:
    frame = LaunchFrame(earth="flat", latitude=39.0, elevation=0.0)
    wind = Surroundings(
        frame, FlatGravity(), lambda t, pos: np.tile([0.0, 10.0, 0.0], (len(pos), 1))
    )
    sensing = Sensing(
        _spec(), 1, PointMass(), wind, Isa(IsaConfig()), RAIL, lambda m: np.full_like(m, X_CG)
    )
    velocity = np.array([0.0, 10.0, -100.0])  # moving with the wind: relative velocity is vertical
    truth = sensing.truth(_start(7, vel=(velocity, np.zeros(3))))
    np.testing.assert_allclose(truth.body_to_ned[:, 0], [0.0, 0.0, -1.0], atol=1e-12)


# -- the other sensors ----------------------------------------------------------------------------


def test_the_barometer_reads_the_pressure_of_the_atmosphere() -> None:
    sensing = _sensing(PointMass())
    start = _start(7, pos=([0.0, 0.0, -3000.0], np.zeros(3)), vel=([0.0, 0.0, -50.0], np.zeros(3)))
    truth = sensing.truth(start)
    expected = float(Isa(IsaConfig()).state(np.array([3000.0])).ambient_pressure[0])
    assert sensing.barometer(truth, at_imu=False) == pytest.approx(expected)
    # the barometer sits at the IMU, ARM metres ahead of the CG: up the (vertical) axis
    at_imu = float(Isa(IsaConfig()).state(np.array([3000.0 + ARM])).ambient_pressure[0])
    assert sensing.barometer(truth) == pytest.approx(at_imu)
    assert truth.altitude == pytest.approx(3000.0)
    assert truth.dynamic_pressure > 0.0 and truth.mach > 0.0


def test_the_magnetometer_reads_the_site_field_in_body_axes() -> None:
    sensing = _sensing(Planar(None, NORMAL))  # type: ignore[arg-type]
    quat = rail_attitude(RAIL[np.newaxis], NORMAL)[0]
    start = _start(14, quat=(quat, np.zeros(4)))
    reading = sensing.magnetometer(sensing.truth(start))
    expected = field_in_body(
        rotation_matrix(quat),
        field_ned(FIELD.total_uT, FIELD.inclination_deg, FIELD.declination_deg),
    )
    np.testing.assert_allclose(reading, expected)


def test_the_gps_antenna_moves_with_the_rotation() -> None:
    sensing = _sensing(SixDof(None, NORMAL))  # type: ignore[arg-type]
    w = np.array([0.0, 0.9, 0.0])
    start = _start(
        14,
        pos=([10.0, 20.0, -300.0], np.zeros(3)),
        vel=([40.0, 0.0, 0.0], np.zeros(3)),
        quat=([1.0, 0.0, 0.0, 0.0], 0.0),
        omega=(w, np.zeros(3)),
    )
    fix = sensing.gps(sensing.truth(start))
    arm = np.array([X_CG - X_ANTENNA, 0.0, 0.0])
    np.testing.assert_allclose(fix.position, [10.0 + arm[0], 20.0, -300.0])
    np.testing.assert_allclose(fix.velocity, np.array([40.0, 0.0, 0.0]) + np.cross(w, arm))
    assert fix.valid and fix.time == 1.0


# -- noise ----------------------------------------------------------------------------------------


def test_noise_off_gives_the_truth_and_noise_on_changes_it() -> None:
    start = _start(7, vel=([30.0, 5.0, -150.0], [-2.0, 0.5, -30.0]))
    ideal, noisy = _sensing(PointMass()), _sensing(PointMass(), _spec(noisy=True))
    truth = ideal.truth(start)
    np.testing.assert_array_equal(ideal.imu(truth).accelerometer, ideal.imu_truth(truth)[0])
    assert not np.allclose(noisy.imu(truth).accelerometer, ideal.imu_truth(truth)[0])
    assert noisy.barometer(truth) != ideal.barometer(truth)


def test_the_same_seed_gives_the_same_readings_and_each_sensor_has_its_own_stream() -> None:
    start = _start(7, vel=([30.0, 5.0, -150.0], [-2.0, 0.5, -30.0]))
    a, b = _sensing(PointMass(), _spec(True), seed=3), _sensing(PointMass(), _spec(True), seed=3)
    truth = a.truth(start)
    np.testing.assert_array_equal(a.imu(truth).accelerometer, b.imu(truth).accelerometer)
    # reading the barometer first does not shift the IMU's noise
    a.barometer(truth)
    a.gps(truth)
    np.testing.assert_array_equal(a.imu(truth).gyro, b.imu(truth).gyro)
    other = _sensing(PointMass(), _spec(True), seed=4)
    assert not np.array_equal(other.imu(truth).gyro, b.imu(truth).gyro)


def test_a_sensor_that_is_not_fitted_is_refused() -> None:
    sensing = _sensing(PointMass(), AvionicsSpec())
    truth = sensing.truth(_start(7, on_rail=True))
    for read in (sensing.imu, sensing.barometer, sensing.gps, sensing.magnetometer):
        with pytest.raises(ConfigError):
            read(truth)


def test_the_burn_flag_reaches_the_noise_models() -> None:
    spec = AvionicsSpec(
        imu=ImuSpec(
            accelerometer=_inertial(True, noise_density=0.0, noise_density_burn=1.0),
            gyro=_inertial(True),
        )
    )
    start = _start(7, on_rail=True)
    quiet = _sensing(PointMass(), spec, seed=1, burning=lambda t: False)
    loud = _sensing(PointMass(), spec, seed=1, burning=lambda t: True)
    assert not np.allclose(
        quiet.imu(quiet.truth(start)).accelerometer, loud.imu(loud.truth(start)).accelerometer
    )
