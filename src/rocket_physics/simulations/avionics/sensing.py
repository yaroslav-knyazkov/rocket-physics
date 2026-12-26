"""`simulations/avionics/sensing.py` -- L3: the only code of the avionics loop that reads the true
state (architecture-dof-ekf §7.1, §7.2). For any of the three models it builds the true values
the sensors measure, then lets the error models of `models/sensors/` turn them into readings.

    f_b   = R^T (a - g) + alpha x r_imu + omega x (omega x r_imu)     accelerometer, at the IMU
    omega_b = omega                                                   gyro
    r_imu = (x_cg - x_imu, y_imu, z_imu)                              CG -> IMU, body axes

`a` is the CG acceleration, `alpha = d omega/dt`; both are the flight's own derivatives at the
sample (`StepStart.rates()`), so the truth never differs from what the integrator used. The
attitude `R` and the rates come from `Dynamics.body_axes`: the quaternion of a rigid body, the
zero-roll frame of the point mass (and of a body under a canopy). The barometer reads the pressure
of the scenario's atmosphere, the GPS the antenna's position and velocity, the magnetometer the
site field in body axes. With `noise_enabled = false` a sensor reads the truth.

One `Sensing` serves one member of one flight (`member`, as `VerticalSensing`).

Implements: eq:sensors:imu-truth
Implements: eq:sensors:kinematic-alpha
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from rocket_physics.config.avionics import AvionicsSpec
from rocket_physics.dynamics.models import Dynamics
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.errors import ConfigError
from rocket_physics.models.protocols import AtmosphereModel
from rocket_physics.models.sensors.barometer import Barometer
from rocket_physics.models.sensors.gps import Gps, GpsFix
from rocket_physics.models.sensors.inertial import InertialSensor
from rocket_physics.models.sensors.magnetometer import Magnetometer
from rocket_physics.models.sensors.noisy import sensor_rng
from rocket_physics.models.sensors.quantities import specific_force, specific_force_body
from rocket_physics.simulations.march import StepStart


@dataclass(frozen=True)
class Truth:
    """What the sensors measure, at the start of a step, for one member. Vectors are `(3,)`, in
    NED unless the name says body; `x_cg` is metres aft of the nose tip, `pressure` is `None`
    where the atmosphere does not give it."""

    t: float
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray  # CG, dv/dt
    gravity: np.ndarray
    body_to_ned: np.ndarray  # (3, 3)
    omega: np.ndarray  # body
    alpha: np.ndarray  # body, d omega/dt
    x_cg: float
    altitude: float
    pressure: float | None
    mach: float
    dynamic_pressure: float
    burning: bool

    @property
    def cg_specific_force(self) -> np.ndarray:
        """`a - g` at the centre of mass (NED): what the loss limit of the GPS looks at."""
        return specific_force(self.acceleration, self.gravity)


@dataclass(frozen=True)
class ImuReading:
    time: float
    accelerometer: np.ndarray  # (3,), m/s^2, body axes
    gyro: np.ndarray  # (3,), rad/s, body axes


class Sensing:
    """The true values behind the sensors and their readings.

    `centre_of_mass(mass)` is the station (m aft of the nose tip) of the CG for an array of masses;
    `burning(t)` says whether the motor burns; `released()` says whether the member's canopy took
    the attitude away (a rigid body then follows the zero-roll frame). Sensors that are not
    fitted raise `ConfigError` when read."""

    def __init__(
        self,
        spec: AvionicsSpec,
        seed: int,
        dynamics: Dynamics,
        surroundings: Surroundings,
        atmosphere: AtmosphereModel,
        rail_direction: np.ndarray,
        centre_of_mass: Callable[[np.ndarray], np.ndarray],
        burning: Callable[[float], bool] = lambda t: False,
        released: Callable[[], bool] = lambda: False,
        member: int = 0,
    ) -> None:
        self.spec = spec
        self._dynamics, self._surroundings, self._atmosphere = dynamics, surroundings, atmosphere
        self._rail = np.asarray(rail_direction, dtype=float).reshape(-1, 3)[member : member + 1]
        self._centre_of_mass, self._burning, self._released = centre_of_mass, burning, released
        self._member = slice(member, member + 1)
        self._last_rate: tuple[float, np.ndarray, np.ndarray] | None = None  # t, omega, alpha
        self._accelerometer = (
            None
            if spec.imu is None
            else InertialSensor(spec.imu.accelerometer, sensor_rng(seed, "imu.accelerometer"))
        )
        self._gyro = (
            None
            if spec.imu is None
            else InertialSensor(spec.imu.gyro, sensor_rng(seed, "imu.gyro"))
        )
        self._barometer = (
            None
            if spec.barometer is None
            else Barometer(spec.barometer, sensor_rng(seed, "barometer"), atmosphere)
        )
        self._gps = None if spec.gps is None else Gps(spec.gps, sensor_rng(seed, "gps"))
        self._magnetometer = (
            None
            if spec.magnetometer is None
            else Magnetometer(spec.magnetometer, sensor_rng(seed, "magnetometer"))
        )

    # -- the truth --------------------------------------------------------------------------

    def truth(self, start: StepStart) -> Truth:
        member = self._member
        y, dy = start.y[member], start.rates()[member]
        pos, vel, mass = y[:, 0:3], y[:, 3:6], y[0, 6]
        where = self._surroundings.at(start.t, pos)
        v_rel = vel - where.v_air
        released = np.array([bool(self._released())])
        kinematics = self._dynamics.body_axes(
            y, dy, v_rel, self._rail, start.on_rail[member], released
        )
        omega = kinematics.omega[0]
        alpha = self._angular_acceleration(start.t, omega, kinematics.alpha[0])
        atmosphere = self._atmosphere.state(where.altitude)
        speed = float(np.linalg.norm(v_rel))
        density = float(atmosphere.density[0])
        sound = atmosphere.speed_of_sound
        pressure = atmosphere.ambient_pressure
        return Truth(
            t=start.t,
            position=pos[0],
            velocity=vel[0],
            acceleration=dy[0, 3:6],
            gravity=where.g[0],
            body_to_ned=kinematics.R[0],
            omega=omega,
            alpha=alpha,
            x_cg=float(self._centre_of_mass(np.array([mass]))[0]),
            altitude=float(where.altitude[0]),
            pressure=None if pressure is None else float(pressure[0]),
            mach=0.0 if sound is None else speed / float(sound[0]),
            dynamic_pressure=0.5 * density * speed**2,
            burning=bool(self._burning(start.t)),
        )

    def _angular_acceleration(self, t: float, omega: np.ndarray, alpha: np.ndarray) -> np.ndarray:
        """`alpha = d omega / dt` of the body, in body axes.

        A model without angular dynamics (the point mass, a member under a canopy) turns its axis
        kinematically: it reports a rate but no `alpha`. The IMU point's velocity `v + omega x r`
        still changes by `Delta omega x r`, so the specific force there needs the `alpha x r` that
        makes up the difference: a backward difference of the rate over the step before (the body
        components of `alpha` are the derivative of the components, `omega x omega = 0`). A rigid
        body's own `alpha` is used as it is."""
        last = self._last_rate
        if last is not None and last[0] == t:
            return last[2]  # the same instant read again (several sensors at one step start)
        if last is not None and t < last[0]:
            return alpha  # an earlier instant (a delayed read): leave the running difference alone
        if not alpha.any() and omega.any() and last is not None:
            alpha = (omega - last[1]) / (t - last[0])
        self._last_rate = (t, omega, alpha)
        return alpha

    def imu_truth(self, truth: Truth) -> tuple[np.ndarray, np.ndarray]:
        """`(f_b, omega_b)`: the specific force at the IMU and the body rate.

        Implements: eq:sensors:imu-truth
        """
        imu = self.spec.imu
        if imu is None:
            raise ConfigError("no IMU is fitted")
        arm = np.array(imu.point.from_cg(truth.x_cg))
        force = specific_force_body(
            truth.body_to_ned, truth.acceleration, truth.gravity, truth.omega, truth.alpha, arm
        )
        return force, truth.omega

    # -- the readings -----------------------------------------------------------------------

    def imu(self, truth: Truth) -> ImuReading:
        force, omega = self.imu_truth(truth)  # refuses a missing IMU
        assert self._accelerometer is not None and self._gyro is not None
        return ImuReading(
            truth.t,
            self._accelerometer.measure(force, burning=truth.burning),
            self._gyro.measure(omega, burning=truth.burning),
        )

    def static_pressure(self, truth: Truth, at_imu: bool = True) -> float:
        """The true static pressure the barometer sits in. It sits at the IMU, the point the filter
        navigates (`at_imu = False`: at the CG, for a reference taken at the pad origin)."""
        if truth.pressure is None:
            raise ConfigError("a barometer needs an atmosphere that gives the pressure")
        if not at_imu or self.spec.imu is None:
            return truth.pressure
        arm = np.array(self.spec.imu.point.from_cg(truth.x_cg))
        up = -float((truth.body_to_ned @ arm)[2])  # the IMU is `up` metres above the CG
        shifted = self._atmosphere.state(np.array([truth.altitude + up])).ambient_pressure
        return truth.pressure if shifted is None else float(shifted[0])

    def barometer(self, truth: Truth, at_imu: bool = True) -> float:
        """One reading of `static_pressure`."""
        if self._barometer is None:
            raise ConfigError("no barometer is fitted")
        return self._barometer.measure(
            self.static_pressure(truth, at_imu), truth.dynamic_pressure, truth.mach
        )

    def gps(self, truth: Truth) -> GpsFix:
        """The fix of the state at `truth.t`; the task that owns the GPS delays it."""
        if self._gps is None or self.spec.gps is None:
            raise ConfigError("no GPS is fitted")
        arm = np.array(self.spec.gps.antenna.from_cg(truth.x_cg))
        return self._gps.measure(
            truth.t,
            truth.position,
            truth.velocity,
            truth.body_to_ned,
            truth.omega,
            arm,
            float(np.linalg.norm(truth.cg_specific_force)),
        )

    def magnetometer(self, truth: Truth) -> np.ndarray:
        if self._magnetometer is None:
            raise ConfigError("no magnetometer is fitted")
        return self._magnetometer.measure(truth.body_to_ned, truth.burning)
