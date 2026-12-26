"""`simulations/avionics/loop.py` -- L3: the avionics loop of a flight (architecture-dof-ekf §9).

    IMU task ------------> EKF.process_imu          baro task --> EKF.update_baro
    GPS task (delayed) --> EKF.update_gps_delayed   mag task  --> EKF.update_mag
    consumer task (optional): consumer(NavEstimate) -> command | None --> actuator.command

Every box is a task with its own rate (`control/tasks.py`); the GPS task also has the latency of its
fix and starts on every period (`pipelined`). `Sensing` is the only part that reads the true state;
the filter is given readings only. The library ships no controller: the *consumer* is any callable
you bring (it sees the `NavEstimate` of the IMU point; `to_cg` moves it to the centre of mass), and
without one the run just records truth, readings and estimates.

`Avionics` has the interface of `FlightControl` (`times`, `before_step`, `force`, `histories`), so
`run_flight(..., control=avionics)` runs it; one object serves one flight.
`run_flight_from_scenario` builds it from `[avionics]` (`simulations/scenario_avionics.py`).

Start: the flight starts at rest on the pad. At the first step the pad readings (`pad_readings`
samples of the IMU, magnetometer and barometer, at rest) align the filter (TRIAD, `alignment.py`)
and give the reference pressure; zero-velocity updates then hold it until the accelerometer shows
liftoff.

Time: an IMU sample read at `t_k` is used by the filter over the interval ending at the next
sample, as the mean of the two readings (the trapezoid, second order); a baro, magnetometer or GPS
reading that falls between two samples first brings the filter up to its time with the newest
reading held. A GPS fix valid at `t_v` and delivered `latency` later is replayed
(`update_gps_delayed`); a fix older than the replay buffer is skipped and counted, never fatal.

Process noise `Q` and measurement noise `R` come from the sensor specs (`filter_noise`, `R` in the
update methods). The spec keeps its datasheet values when a sensor's `noise_enabled` is false: the
readings are then ideal and the filter just trusts them as much as before.

Implements: eq:estimation:ekf-noise-from-specs
Docs: dev/docs/latex/control/estimation.tex.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, replace
from typing import Any

import numpy as np

from rocket_physics.actuators.interface import Actuator, reset_actuator
from rocket_physics.config.avionics import AvionicsSpec
from rocket_physics.constants import STANDARD_GRAVITY_M_S2
from rocket_physics.control.tasks import Scheduler, Task
from rocket_physics.dynamics.translational import Air, ExtraForce
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.estimation.alignment import (
    AlignmentError,
    AlignmentSpec,
    align_on_pad,
    dcm_to_quat,
)
from rocket_physics.estimation.ekf import (
    ERROR_STATE_NAMES,
    EkfNoise,
    ErrorStateEkf,
    NavEstimate,
    ReplayBufferError,
    quat_to_dcm,
)
from rocket_physics.estimation.pressure_height import height_std, isa_height
from rocket_physics.models.sensors.quantities import field_in_body, field_ned
from rocket_physics.simulations.avionics.sensing import ImuReading, Sensing, Truth
from rocket_physics.simulations.march import StepStart
from rocket_physics.types.results import SensorLog, SensorSeries

Consumer = Callable[[NavEstimate], Any]

#: The spread (m) the filter assumes for a barometer height is at least this (a singular update
#: otherwise, with `noise_std = 0`); as in `control_loop.MIN_HEIGHT_STD`.
MIN_HEIGHT_STD = 1e-3
#: Floors of the other measurement spreads, for the same reason (m, m/s, uT).
MIN_POSITION_STD = 1e-3
MIN_VELOCITY_STD = 1e-4
MIN_FIELD_STD = 1e-3

_SENSOR_NAMES = ("baro", "gps_position", "gps_velocity", "mag", "zupt")


def filter_noise(
    spec: AvionicsSpec, burning: bool = False, baro_height_per_pa: float = 0.0
) -> EkfNoise:
    """The process-noise densities of the filter from the IMU spec (architecture §8.3): the white
    noise densities as they are (`N`, plus the burn term in quadrature while the motor burns), and
    the bias walks `K^2 = K_rw^2 + 2 sigma_gm^2 / tau` (a Gauss-Markov bias by a random walk of the
    same power). `baro_height_per_pa` (m/Pa) turns the barometer's random walk into metres.

    Implements: eq:estimation:ekf-noise-from-specs
    """
    imu = spec.imu
    if imu is None:
        raise ConfigError("the EKF needs an IMU: add [avionics.imu]")
    accel, gyro = imu.accelerometer, imu.gyro

    def walk(sensor: Any) -> float:
        gm = 2.0 * sensor.gm_std**2 / sensor.gm_tau if sensor.gm_tau > 0.0 else 0.0
        return math.sqrt(sensor.rate_random_walk**2 + gm)

    def density(sensor: Any) -> float:
        return math.hypot(sensor.noise_density, sensor.noise_density_burn if burning else 0.0)

    baro = spec.barometer
    scale = spec.ekf.q_scale
    return EkfNoise(
        accel_noise=density(accel),
        gyro_noise=density(gyro),
        accel_bias_walk=walk(accel),
        gyro_bias_walk=walk(gyro),
        baro_bias_walk=0.0 if baro is None else baro.random_walk * baro_height_per_pa,
        scale=_q_scale(scale, spec.baro_bias_estimated),
    )


def _q_scale(scale: Any, with_baro: bool) -> np.ndarray:
    q = np.ones(16 if with_baro else 15)
    q[3:6], q[6:9] = scale.velocity, scale.angle
    q[9:12], q[12:15] = scale.accel_bias, scale.gyro_bias
    return q


@dataclass(frozen=True)
class _ImuSample:
    t: float
    reading: ImuReading
    force_truth: np.ndarray
    omega_truth: np.ndarray
    burning: bool
    position: np.ndarray  # truth at the IMU point, NED
    velocity: np.ndarray
    attitude: np.ndarray  # quaternion, body -> NED


class _Rows:
    """Rows of one sensor, turned into arrays at the end."""

    def __init__(self, columns: tuple[str, ...]) -> None:
        self.columns = columns
        self.time: list[float] = []
        self.truth: list[np.ndarray] = []
        self.measured: list[np.ndarray] = []

    def add(self, t: float, truth: Any, measured: Any) -> None:
        self.time.append(t)
        self.truth.append(np.atleast_1d(np.asarray(truth, dtype=float)))
        self.measured.append(np.atleast_1d(np.asarray(measured, dtype=float)))

    def series(self) -> SensorSeries:
        width = len(self.columns)
        return SensorSeries(
            np.array(self.time),
            np.array(self.truth).reshape(-1, width),
            np.array(self.measured).reshape(-1, width),
            self.columns,
        )


_XYZ = ("x", "y", "z")
_NED = ("n", "e", "d")


class Avionics:
    """The loop of one flight: sensors, filter, optional consumer and actuator, and what is logged.

    `gravity_at_height(h)` is the gravity magnitude (m/s^2) at the height `h` above the pad: the
    model the filter knows. `consumer(NavEstimate)` may return a command (anything the actuator
    takes) or `None` (no command now); a command reaches `actuator.command` `consumer_latency`
    seconds after the computation started. `force` is the actuator as an extra force of the flight
    (`point_mass_force`); a rigid body takes the actuator through its loads instead
    (`actuators/rigid_body.py`) and needs no `force`.
    """

    def __init__(
        self,
        spec: AvionicsSpec,
        sensing: Sensing,
        *,
        gravity_at_height: Callable[[float], float] = lambda h: STANDARD_GRAVITY_M_S2,
        consumer: Consumer | None = None,
        actuator: Actuator | None = None,
        force: ExtraForce | None = None,
    ) -> None:
        imu = spec.imu
        if imu is None:
            raise ConfigError("the EKF needs an IMU: add [avionics.imu]")
        if spec.magnetometer is None and spec.pad_roll_deg is None:
            raise ConfigError(
                "the pad alignment needs a magnetometer ([avionics.magnetometer]) or "
                "avionics.pad_roll_deg (the compass azimuth of the body y axis on the rail)"
            )
        self.spec, self._sensing = spec, sensing
        self._gravity_at_height = gravity_at_height
        self._consumer, self.actuator, self._force = consumer, actuator, force
        if actuator is not None:
            reset_actuator(actuator)
        self.command: Any = 0.0
        self._imu_period = 1.0 / imu.accelerometer.sample_rate_hz
        if not math.isclose(imu.gyro.sample_rate_hz, imu.accelerometer.sample_rate_hz):
            raise ConfigError("the accelerometer and the gyro of the IMU share one sample rate")

        self._now: StepStart | None = None
        self._truth: Truth | None = None
        self._ekf: ErrorStateEkf | None = None
        self._p_pad = math.nan
        self._field = np.zeros(3)
        self._height_per_pa = 0.0
        self._last: _ImuSample | None = None
        self._burning = False
        self._last_t = -math.inf
        self._log: list[dict[str, Any]] = []
        self._rows = {
            "accelerometer": _Rows(tuple(f"f_{c}" for c in _XYZ)),
            "gyro": _Rows(tuple(f"omega_{c}" for c in _XYZ)),
            "barometer": _Rows(("pressure",)),
            "gps": _Rows(tuple(f"p_{c}" for c in _NED) + tuple(f"v_{c}" for c in _NED)),
            "magnetometer": _Rows(tuple(f"m_{c}" for c in _XYZ)),
        }
        self._ekf_rows = _Rows(
            tuple(f"p_{c}" for c in _NED)
            + tuple(f"v_{c}" for c in _NED)
            + ("q_0", "q_1", "q_2", "q_3")
        )
        self._sigma_rows: list[np.ndarray] = []
        self.skipped = {"invalid": 0, "replay_buffer": 0}

        tasks = [
            Task(
                "imu",
                imu.accelerometer.sample_rate_hz,
                run=lambda t: self._read_imu(),
                publish=self._publish_imu,
            )
        ]
        if spec.barometer is not None:
            tasks.append(
                Task(
                    "barometer",
                    spec.barometer.sample_rate_hz,
                    run=lambda t: self._read_barometer(),
                    publish=self._publish_barometer,
                )
            )
        if spec.gps is not None:
            tasks.append(
                Task(
                    "gps",
                    spec.gps.sample_rate_hz,
                    run=self._read_gps,
                    publish=self._publish_gps,
                    latency=spec.gps.latency,
                    pipelined=True,
                )
            )
        if spec.magnetometer is not None:
            tasks.append(
                Task(
                    "magnetometer",
                    spec.magnetometer.sample_rate_hz,
                    run=lambda t: self._read_magnetometer(),
                    publish=self._publish_magnetometer,
                )
            )
        if consumer is not None:
            tasks.append(
                Task(
                    "consumer",
                    spec.consumer_rate_hz or imu.accelerometer.sample_rate_hz,
                    run=self._compute,
                    publish=self._send,
                    latency=spec.consumer_latency,
                    start_time=spec.consumer_start,
                )
            )
        self._tasks = tuple(tasks)
        self._scheduler: Scheduler | None = None

    # -- what the flight calls -------------------------------------------------------------------

    def times(self, t_end: float) -> list[float]:
        """Every start and result time up to `t_end`: the step grid must contain them."""
        self._scheduler = Scheduler(self._tasks, t_end)
        return self._scheduler.times

    def before_step(self, start: StepStart) -> None:
        """Called at the start of every step: start up on the first, then do what falls due and log
        the estimate."""
        assert self._scheduler is not None, "call `times` before the flight"
        if start.t <= self._last_t:
            raise ConfigError(
                "an Avionics loop serves one flight: its filter and logs hold the last one. "
                "Build a new one (run_flight_from_scenario does) for the next flight."
            )
        self._last_t = start.t
        self._now, self._truth = start, None
        if self._ekf is None:
            self._start_up()
        self._scheduler.advance(start.t)
        self._log.append(self._record())

    def force(
        self, t: float, step: int, pos: np.ndarray, vel: np.ndarray, mass: np.ndarray, air: Air
    ) -> np.ndarray:
        """The actuator's force as an extra force of the flight (zero without an actuator)."""
        if self._force is None:
            return np.zeros_like(pos)
        force = self._force(t, step, pos, vel, mass, air)
        if force.shape != pos.shape:
            raise ModelError(
                f"the force of the actuator has shape {force.shape}, the flight needs "
                f"shape {pos.shape} (one row of 3 numbers, NED, per member)"
            )
        if self._log and self._last_t == t:
            self._log[-1]["actuator_force"] = float(np.linalg.norm(force[0]))
        return force

    def histories(self, t: np.ndarray) -> dict[str, np.ndarray]:
        """What was logged, `(1, K)` each, at the samples `t`: the value at the start of the step
        that begins at the sample (the last sample has the value of the last step)."""
        at = np.minimum(np.arange(t.size), len(self._log) - 1)
        return {
            name: np.array([row[name] for row in self._log])[at][np.newaxis]
            for name in self._log[0]
        }

    def sensor_log(self) -> SensorLog:
        """The raw readings, the filter against the truth, and the counts of a finished flight."""
        ekf = self._require_ekf()
        series = {name: rows.series() for name, rows in self._rows.items() if rows.time}
        truth = self._ekf_rows.series()
        names = ERROR_STATE_NAMES[: ekf.nominal.error_dim]
        sigma = np.array(self._sigma_rows).reshape(-1, len(names))
        return SensorLog(
            series=series,
            ekf=truth,
            ekf_sigma=sigma,
            sigma_names=names,
            rejected={k: int(ekf.rejected_count.get(k, 0)) for k in _SENSOR_NAMES},
            skipped=dict(self.skipped),
            liftoff_time=ekf.liftoff_time,
        )

    @property
    def ekf(self) -> ErrorStateEkf:
        return self._require_ekf()

    # -- start-up on the pad --------------------------------------------------------------------

    def _require_ekf(self) -> ErrorStateEkf:
        if self._ekf is None:
            raise ConfigError("the avionics loop has not started: run the flight first")
        return self._ekf

    def _truth_now(self) -> Truth:
        assert self._now is not None
        if self._truth is None:
            self._truth = self._sensing.truth(self._now)
        return self._truth

    def attitude_released(self) -> bool:
        """The member's canopy has taken the attitude away (read from the newest step)."""
        flags = None if self._now is None else self._now.attitude_released
        return False if flags is None else bool(flags[0])

    def _start_up(self) -> None:
        """Pad readings at rest -> alignment, reference pressure, the filter."""
        spec, sensing, now = self.spec, self._sensing, self._now
        assert now is not None
        truth = self._truth_now()
        speed = float(np.linalg.norm(truth.velocity))
        if now.t != 0.0 or speed > 1e-6:
            raise ConfigError(
                "an Avionics loop starts at rest on the pad at t = 0 (it aligns there); "
                f"this flight starts at t = {now.t:g} s with speed {speed:g} m/s"
            )
        rest = replace(
            truth,
            acceleration=np.zeros(3),
            omega=np.zeros(3),
            alpha=np.zeros(3),
            dynamic_pressure=0.0,
            mach=0.0,
            burning=False,
        )
        imu = spec.imu
        assert imu is not None
        n = spec.pad_readings
        readings = [sensing.imu(rest) for _ in range(n)]
        accel = np.array([r.accelerometer for r in readings])
        gyro = np.array([r.gyro for r in readings])
        pad_force = np.linalg.norm(accel, axis=1)  # |f| at rest: the liftoff reference

        baro, mag = spec.barometer, spec.magnetometer
        self._p_pad = (
            math.nan
            if baro is None
            else float(np.mean([sensing.barometer(rest, at_imu=False) for _ in range(n)]))
        )
        if baro is not None:
            self._height_per_pa = height_std(self._p_pad, 1.0)
        baro_state = spec.baro_bias_estimated
        if baro_state and baro is None:
            raise ConfigError("avionics.ekf.baro_bias_state needs [avionics.barometer]")

        a, g = imu.accelerometer, imu.gyro
        alignment_spec = AlignmentSpec(
            accel_noise=a.noise_density,
            accel_bias_std=math.hypot(a.bias_std, a.bias),
            gyro_noise=g.noise_density,
            gyro_bias_std=g.gm_std,
            mag_noise=0.0 if mag is None else _field_std(mag, burning=False),
            declination_std_deg=0.0 if mag is None else mag.field.declination_std_deg,
            position_std=spec.ekf.pad_position_std,
            velocity_std=spec.ekf.pad_velocity_std,
            baro_bias_std=(
                None
                if not baro_state or baro is None
                else self._height_per_pa * baro.noise_std / math.sqrt(n)
            ),
        )
        try:
            if mag is not None:
                self._field = field_ned(
                    mag.field.total_uT, mag.field.inclination_deg, mag.field.declination_deg
                )
                mags = np.array([sensing.magnetometer(rest) for _ in range(n)])
                pad = align_on_pad(
                    accel,
                    gyro,
                    dt=self._imu_period,
                    spec=alignment_spec,
                    magnetometer=mags,
                    field_ned=self._field,
                )
            else:
                pad = align_on_pad(
                    accel,
                    gyro,
                    dt=self._imu_period,
                    spec=alignment_spec,
                    pad_roll_deg=spec.pad_roll_deg,
                )
        except AlignmentError as exc:
            raise ConfigError(f"the pad alignment failed: {exc}") from exc

        arm = np.array(imu.point.from_cg(truth.x_cg))
        horizon = 0.0
        if spec.gps is not None and spec.ekf.replay_gps:
            horizon = spec.gps.latency + 3.0 * self._imu_period
        self._ekf = ErrorStateEkf(
            pad.attitude,
            pad.covariance,
            filter_noise(spec, False, self._height_per_pa),
            position=quat_to_dcm(pad.attitude) @ arm,  # the IMU point, from the pad survey
            gyro_bias=pad.gyro_bias,
            baro_bias=0.0 if baro_state else None,
            gravity=self._gravity_at_height,
            gate_probability=spec.gate_probability,
            time=now.t,
            replay_horizon=horizon,
            zupt_std=spec.ekf.zupt_std,
            liftoff_threshold_g=spec.liftoff_threshold_g,
            liftoff_samples=spec.liftoff_samples,
            pad_specific_force=float(np.mean(pad_force)),
            pad_specific_force_std=float(np.std(pad_force, ddof=1)),
            liftoff_fraction=spec.ekf.liftoff_fraction,
            liftoff_sigmas=spec.ekf.liftoff_sigmas,
        )

    # -- the tasks: IMU --------------------------------------------------------------------------

    def _read_imu(self) -> _ImuSample:
        assert self._scheduler is not None
        truth = self._truth_now()
        reading = self._sensing.imu(truth)
        force, omega = self._sensing.imu_truth(truth)
        arm = np.array(self.spec.imu.point.from_cg(truth.x_cg))  # type: ignore[union-attr]
        R = truth.body_to_ned
        return _ImuSample(
            truth.t,
            reading,
            force,
            omega,
            truth.burning,
            truth.position + R @ arm,
            truth.velocity + R @ np.cross(truth.omega, arm),
            dcm_to_quat(R),
        )

    def _publish_imu(self, t: float, sample: _ImuSample) -> None:
        ekf = self._require_ekf()
        previous = self._last
        if sample.burning != self._burning:
            self._burning = sample.burning
            ekf.set_noise(filter_noise(self.spec, sample.burning, self._height_per_pa))
        if previous is not None and t > ekf.time + 1e-12:
            ekf.process_imu(
                0.5 * (previous.reading.accelerometer + sample.reading.accelerometer),
                0.5 * (previous.reading.gyro + sample.reading.gyro),
                t - ekf.time,
            )
        self._last = sample
        reading = sample.reading
        self._rows["accelerometer"].add(t, sample.force_truth, reading.accelerometer)
        self._rows["gyro"].add(t, sample.omega_truth, reading.gyro)
        estimate = ekf.nominal
        sign = 1.0 if float(estimate.attitude @ sample.attitude) >= 0.0 else -1.0  # q = -q
        self._ekf_rows.add(
            t,
            np.concatenate([sample.position, sample.velocity, sign * sample.attitude]),
            np.concatenate([estimate.position, estimate.velocity, estimate.attitude]),
        )
        self._sigma_rows.append(np.sqrt(np.diag(ekf.estimate().covariance)))

    def _advance_to(self, t: float) -> None:
        """Bring the filter up to `t`, between IMU samples, with the newest reading held."""
        ekf, last = self._require_ekf(), self._last
        if last is not None and t > ekf.time + 1e-9:
            ekf.predict(last.reading.accelerometer, last.reading.gyro, t - ekf.time)

    # -- the tasks: barometer, magnetometer -----------------------------------------------------

    def _read_barometer(self) -> tuple[float, float, float]:
        truth = self._truth_now()
        measured = self._sensing.barometer(truth)
        return truth.t, self._sensing.static_pressure(truth), measured

    def _publish_barometer(self, t: float, record: tuple[float, float, float]) -> None:
        _, truth_pressure, pressure = record
        baro = self.spec.barometer
        assert baro is not None
        self._rows["barometer"].add(t, truth_pressure, pressure)
        self._advance_to(t)
        height = float(isa_height(pressure) - isa_height(self._p_pad))
        std = max(height_std(pressure, baro.noise_std), MIN_HEIGHT_STD)
        self._require_ekf().update_baro(height, std, baro.lag)

    def _read_magnetometer(self) -> tuple[np.ndarray, np.ndarray, bool]:
        truth = self._truth_now()
        field = field_in_body(truth.body_to_ned, self._field)
        return field, self._sensing.magnetometer(truth), truth.burning

    def _publish_magnetometer(self, t: float, record: tuple[np.ndarray, np.ndarray, bool]) -> None:
        field, measured, burning = record
        mag = self.spec.magnetometer
        assert mag is not None
        self._rows["magnetometer"].add(t, field, measured)
        self._advance_to(t)
        self._require_ekf().update_mag(measured, _field_std(mag, burning), self._field)

    # -- the tasks: GPS ---------------------------------------------------------------------------

    def _read_gps(self, t: float) -> tuple[float, Any, np.ndarray]:
        """The fix of the state at the start, with the true antenna state to log beside it."""
        truth = self._truth_now()
        gps = self.spec.gps
        assert gps is not None
        fix = self._sensing.gps(truth)
        arm = np.array(gps.antenna.from_cg(truth.x_cg))
        R = truth.body_to_ned
        true_state = np.concatenate(
            [truth.position + R @ arm, truth.velocity + R @ np.cross(truth.omega, arm)]
        )
        return t, fix, true_state

    def _publish_gps(self, t: float, record: tuple[float, Any, np.ndarray]) -> None:
        valid_time, fix, true_state = record
        gps = self.spec.gps
        assert gps is not None
        self._rows["gps"].add(valid_time, true_state, np.concatenate([fix.position, fix.velocity]))
        ekf = self._require_ekf()
        if not fix.valid or not (
            np.all(np.isfinite(fix.position)) and np.all(np.isfinite(fix.velocity))
        ):
            self.skipped["invalid"] += 1
            return
        horizontal = max(math.hypot(gps.sigma_horizontal, gps.position_gm_std), MIN_POSITION_STD)
        vertical = max(math.hypot(gps.sigma_vertical, gps.position_gm_std), MIN_POSITION_STD)
        velocity_std = max(gps.sigma_velocity, MIN_VELOCITY_STD)
        imu = self.spec.imu
        assert imu is not None
        lever = np.array(
            [
                imu.station - gps.antenna.station,
                gps.antenna.offset_y - imu.offset_y,
                gps.antenna.offset_z - imu.offset_z,
            ]
        )
        if not self.spec.ekf.replay_gps:
            self._advance_to(t)
            ekf.update_gps(fix.position, fix.velocity, horizontal, vertical, velocity_std, lever)
            return
        self._advance_to(valid_time)  # a fix valid between two IMU samples
        try:
            ekf.update_gps_delayed(
                valid_time, fix.position, fix.velocity, horizontal, vertical, velocity_std, lever
            )
        except ReplayBufferError:
            self.skipped["replay_buffer"] += 1

    # -- the tasks: consumer ----------------------------------------------------------------

    def _compute(self, t: float) -> Any:
        assert self._consumer is not None
        return self._consumer(self._require_ekf().estimate())

    def _send(self, t: float, command: Any) -> None:
        if command is None:
            return
        self.command = command
        if self.actuator is not None:
            self.actuator.command(t, command)

    # -- the log ---------------------------------------------------------------------------------

    def _record(self) -> dict[str, Any]:
        """One row per step: the estimate and its spread at the start of the step."""
        ekf = self._require_ekf()
        est = ekf.estimate()
        R = quat_to_dcm(est.attitude)
        x_b, y_b = R[:, 0], R[:, 1]
        sigma = np.sqrt(np.diag(est.covariance))
        row: dict[str, Any] = {
            "est_axis_elevation": math.asin(max(-1.0, min(1.0, -x_b[2]))),
            "est_axis_azimuth": math.atan2(x_b[1], x_b[0]),
            "est_roll": _roll(x_b, y_b),
            "avionics_command": _as_number(self.command),
            "actuator_force": 0.0,  # set by `force` at the first stage of the step
        }
        for name, values, suffixes in (
            ("est_position", est.position, _NED),
            ("est_velocity", est.velocity, _NED),
            ("est_q", est.attitude, ("0", "1", "2", "3")),
            ("est_accel_bias", est.accel_bias, _XYZ),
            ("est_gyro_bias", est.gyro_bias, _XYZ),
            ("est_position_std", sigma[0:3], _NED),
            ("est_velocity_std", sigma[3:6], _NED),
            ("est_attitude_std", sigma[6:9], _XYZ),
        ):
            for suffix, value in zip(suffixes, values, strict=True):
                row[f"{name}_{suffix}"] = float(value)
        for name in _SENSOR_NAMES:
            stats = est.innovations.get(name)
            row[f"nis_{name}"] = math.nan if stats is None else stats.nis
            row[f"accepted_{name}"] = math.nan if stats is None else float(stats.accepted)
        return row


def _field_std(mag: Any, burning: bool) -> float:
    """The spread (uT) the filter assumes for a magnetometer reading: the noise and the residual
    calibration errors in quadrature, plus the burn bias while the motor burns."""
    total = mag.field.total_uT
    parts = [mag.noise_std, mag.hard_iron_std, mag.soft_iron_std * total]
    if burning:
        parts.append(mag.burn_bias)
    return max(math.sqrt(sum(p * p for p in parts)), MIN_FIELD_STD)


def _roll(x_b: np.ndarray, y_b: np.ndarray) -> float:
    """The roll of `y_b` about the axis `x_b`, from the horizontal `y` (zero when `y_b` is
    horizontal and to the right of a rocket flying up); a vertical axis uses East."""
    horizontal = np.cross(np.array([0.0, 0.0, 1.0]), x_b)
    norm = float(np.linalg.norm(horizontal))
    if norm < 1e-9:
        horizontal = np.array([0.0, 1.0, 0.0]) - x_b * x_b[1]
        norm = float(np.linalg.norm(horizontal))
    reference = horizontal / norm
    other = np.cross(x_b, reference)
    return math.atan2(float(y_b @ other), float(y_b @ reference))


def _as_number(command: Any) -> float:
    try:
        return float(command)
    except (TypeError, ValueError):
        return math.nan
