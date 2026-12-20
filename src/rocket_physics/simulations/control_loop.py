"""`simulations/control_loop.py` -- L3: a control loop inside a flight.

    accelerometer, barometer -> VerticalFilter -> controller -> actuator

Each box is a task with its own rate and latency (`control/tasks.py`). The controller sees only the
filter's estimate (`VerticalEstimate`); `VerticalSensing` is the one place that reads the true
state. Any callable `estimate -> command` is a controller, and any `Actuator` can be commanded.

    control = FlightControl(
        my_controller, my_actuator, force, sensing, spec, start_time=3.0, assumed_elevation=1.5
    )
    run_flight(..., control=control)

`FlightControl` takes many parts that must be built by hand (`force` from `point_mass_force`,
`sensing`, a step grid that holds `control.times(t_end)`). The practical way in is a `Scenario`
with a `[control]` block: `run_flight_from_scenario(...)` builds all of it
(`simulations/scenario_control.py`). A `FlightControl` serves one flight; build a new one for the
next (a second flight on the same object is refused).

The loop follows the climb only: once it has seen a positive estimated speed, it ends for good at
the first controller start with an estimated speed <= 0 (the filter assumes the rocket points up),
sends command 0 once, and is silent after. That command 0 also reaches an actuator of your own.

Implements: eq:sensors:baro-height
Docs: dev/docs/latex/control/loop.tex, dev/docs/latex/control/estimation.tex.
"""

from __future__ import annotations

import math
from collections.abc import Callable

import numpy as np

from rocket_physics.actuators.interface import Actuator, reset_actuator
from rocket_physics.config.control import ControlSpec
from rocket_physics.constants import STANDARD_GRAVITY_M_S2
from rocket_physics.control.target_apogee import CoastModel, StartAhead
from rocket_physics.control.tasks import Scheduler, Task
from rocket_physics.dynamics.axis import direction, norm, point_mass_axis
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.dynamics.translational import Air, ExtraForce
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.estimation.pressure_height import height_std, isa_height
from rocket_physics.estimation.vertical import VerticalEstimate, VerticalFilter
from rocket_physics.models.protocols import AtmosphereModel
from rocket_physics.models.sensors.noisy import NoisySensor
from rocket_physics.models.sensors.quantities import axial, specific_force
from rocket_physics.simulations.march import StepStart

#: The filter's `acceleration_std` is at least this (m/s^2): it covers a tilt the filter ignores.
#: It does not cover all of it, see `_Estimator`.
MIN_ACCELERATION_STD = 0.3

#: The spread (m) the filter assumes for a barometer height is at least this: it only keeps a
#: barometer with `noise_std = 0` from giving a zero spread (a singular update). It is kept at 1 mm
#: because the filter's own height spread is a few mm: a floor of 0.1 m would make it ignore the
#: barometer and shift an ideal-sensor flight (see dev/docs/control-fixes-notes.md, F2).
MIN_HEIGHT_STD = 1e-3

#: Pad readings averaged for the reference pressure `p_pad`.
PAD_READINGS = 100


class VerticalSensing:
    """The only part of the loop that touches the truth: what the sensors read."""

    def __init__(
        self,
        surroundings: Surroundings,
        atmosphere: AtmosphereModel,
        rail_direction: np.ndarray,
        accelerometer: NoisySensor,
        barometer: NoisySensor,
    ) -> None:
        self._surroundings, self._atmosphere = surroundings, atmosphere
        self._rail_direction = rail_direction[:1]
        self._accelerometer, self._barometer = accelerometer, barometer

    def accelerometer(self, start: StepStart) -> float:
        """`(a - g) . x_r`: the specific force along the rocket (+g sin(el) at rest on the rail)."""
        pos, vel = start.y[:1, 0:3], start.y[:1, 3:6]
        air = self._surroundings.at(start.t, pos)
        v_hat = direction(vel - air.v_air, norm(vel - air.v_air))
        axis = (
            self._rail_direction
            if start.on_rail[0]
            else point_mass_axis(v_hat, self._rail_direction)
        )
        # `start.acceleration()` is the flight's own true dv/dt: the accelerometer is fed the truth.
        force = specific_force(start.acceleration()[:1], air.g)
        return float(self._accelerometer.measure(axial(force, axis))[0])

    def barometer(self, start: StepStart) -> float:
        """The static pressure at the rocket (Pa)."""
        return float(self._barometer.measure(self._pressure(start.y[:1, 0:3]))[0])

    def pad_pressure(self) -> float:
        """The mean of `PAD_READINGS` barometer readings taken at rest on the pad."""
        pressure = self._pressure(np.zeros((1, 3)))
        return float(np.mean([self._barometer.measure(pressure) for _ in range(PAD_READINGS)]))

    def _pressure(self, pos: np.ndarray) -> np.ndarray:
        pressure = self._atmosphere.state(self._surroundings.altitude(pos)).ambient_pressure
        if pressure is None:
            raise ConfigError("a barometer needs an atmosphere that gives the pressure")
        return pressure


class _Estimator:
    """Feeds the readings to the filter. The accelerometer is its input: the filter predicts at
    every reading with the mean of the last two. A barometer reading first brings the filter up to
    its time with the newest acceleration, then corrects the height.

    Known limit: the filter takes the rocket axis to stay at `assumed_elevation` (the rail's) for
    the whole climb. The accelerometer reads along the axis, so when the axis turns away from the
    rail the vertical acceleration is wrong. In still air the axis stays close to the rail and the
    error is small (speed error 0.17 m/s rms on an 85 degree rail, 0.36 m/s at 80 degrees). With
    wind the axis turns into the relative wind (74 degrees at burnout on an 85 degree rail) and the
    speed error is 1.5 m/s rms (3.1 max) against a reported spread of 0.2 m/s. The target apogee
    is then missed by -4 to -12 m with ideal sensors (too low) and by +5 to +14 m with noisy ones
    (too high; QA check 6d). A vertical rail has no such error."""

    def __init__(self, spec: ControlSpec, p_pad: float, assumed_elevation: float) -> None:
        accel, baro = spec.accelerometer, spec.barometer
        self._filter = VerticalFilter(
            acceleration_std=math.hypot(accel.noise_std, MIN_ACCELERATION_STD),
            bias_std=math.hypot(accel.bias_std, accel.bias),
        )
        self._p_pad, self._pressure_std = p_pad, baro.noise_std
        self._sin_elevation = math.sin(assumed_elevation)
        self._time = 0.0
        self._acceleration: float | None = None  # upward, from the newest reading

    def accelerometer(self, t: float, reading: float) -> None:
        up = reading * self._sin_elevation - STANDARD_GRAVITY_M_S2
        mean = up if self._acceleration is None else 0.5 * (self._acceleration + up)
        self._advance(t, mean)
        self._acceleration = up

    def barometer(self, t: float, pressure: float) -> None:
        self._advance(t, self._acceleration)
        height = float(isa_height(pressure) - isa_height(self._p_pad))
        sigma = max(height_std(pressure, self._pressure_std), MIN_HEIGHT_STD)
        self._filter.update_height(height, sigma)

    def estimate(self, t: float) -> VerticalEstimate:
        self._advance(t, self._acceleration)
        return self._filter.estimate(t)

    def latest(self) -> VerticalEstimate:
        return self._filter.estimate(self._time)

    def _advance(self, t: float, acceleration: float | None) -> None:
        if acceleration is not None and t > self._time:
            self._filter.predict(acceleration, t - self._time)
        self._time = max(self._time, t)


class FlightControl:
    """The loop of one flight: the tasks, the actuator and what is logged.

    `controller(estimate) -> command` is any callable; `force` is the actuator as an extra force of
    the point mass (`actuators/point_mass.py`). The controller task starts at `start_time` and every
    `spec.sample_rate_hz`; its result reaches the actuator `spec.latency` seconds after it started.
    With a `coast_model` the controller is given the estimate coasted forward by that latency
    (`StartAhead`), so a slow computation still answers for the moment it arrives.
    """

    def __init__(
        self,
        controller: Callable[[VerticalEstimate], float],
        actuator: Actuator,
        force: ExtraForce,
        sensing: VerticalSensing,
        spec: ControlSpec,
        *,
        start_time: float,
        assumed_elevation: float,
        coast_model: CoastModel | None = None,
    ) -> None:
        self.actuator, self._force = actuator, force
        reset_actuator(self.actuator)  # a new loop is a new flight: the actuator starts at rest
        self.command = 0.0  # the newest command the actuator has been given
        self._controller = controller
        if coast_model is not None:
            self._controller = StartAhead(
                controller, coast_model, spec.latency, lambda: self.command
            )
        # The true state the tasks that start now look at. A sensor task reads it, not the `t` the
        # scheduler passes: at the burnout jump the step starts 1e-12 s after the task's time.
        self._now: StepStart | None = None
        self._estimator = _Estimator(spec, sensing.pad_pressure(), assumed_elevation)
        self._climbing = False  # an estimated speed > 0 has been seen
        self._ended = False
        self._log: list[dict[str, float]] = []  # one row per step, in the order of the steps
        rate = spec.sample_rate_hz
        self._tasks = (
            Task(
                "accelerometer",
                spec.accelerometer.sample_rate_hz or rate,
                run=lambda t: sensing.accelerometer(self._start()),
                publish=self._estimator.accelerometer,
            ),
            Task(
                "barometer",
                spec.barometer.sample_rate_hz or rate,
                run=lambda t: sensing.barometer(self._start()),
                publish=self._estimator.barometer,
            ),
            Task(
                "controller",
                rate,
                run=self._compute,
                publish=self._send,
                latency=spec.latency,
                start_time=start_time,
            ),
        )
        self._scheduler: Scheduler | None = None

    # -- what the flight calls ---------------------------------------------------------------

    def times(self, t_end: float) -> list[float]:
        """Every start and result time up to `t_end`: the step grid must contain them."""
        self._scheduler = Scheduler(self._tasks, t_end)
        return self._scheduler.times

    def before_step(self, start: StepStart) -> None:
        """Called at the start of every step: do what falls due, then log the state."""
        assert self._scheduler is not None, "call `times` before the flight"
        if self._log and start.t <= self._log[-1]["t"]:
            raise ConfigError(
                "a FlightControl serves one flight: its filter and log hold the last one. "
                "Build a new one (run_flight_from_scenario does) for the next flight."
            )
        self._now = start
        self._scheduler.advance(start.t)
        self._log.append(self._record(start.t))

    def force(
        self, t: float, step: int, pos: np.ndarray, vel: np.ndarray, mass: np.ndarray, air: Air
    ) -> np.ndarray:
        """The actuator's force, as an extra force of the flight. The first stage of a step is at
        the time the step starts: its size is what the log keeps for that sample. (The march gives
        the first stage the very float it gave `before_step` as `StepStart.t`, so `==` is exact.)"""
        force = self._force(t, step, pos, vel, mass, air)
        if force.shape != pos.shape:
            raise ModelError(
                f"the force of the actuator has shape {force.shape}, the flight needs "
                f"shape {pos.shape} (one row of 3 numbers, NED, per member)"
            )
        if self._log and self._log[-1]["t"] == t:
            self._log[-1]["actuator_force"] = float(norm(force)[0])
        return force

    def histories(self, t: np.ndarray) -> dict[str, np.ndarray]:
        """What was logged, `(1, K)` each, at the samples `t`: the value at the start of the step
        that begins at the sample (the last sample has the value of the last step). The march calls
        `before_step` once per step, so row `k` belongs to sample `k`."""
        at = np.minimum(np.arange(t.size), len(self._log) - 1)
        return {
            name: np.array([row[name] for row in self._log])[at][np.newaxis]
            for name in self._log[0]
            if name != "t"
        }

    # -- the tasks -----------------------------------------------------------------------------

    def _start(self) -> StepStart:
        assert self._now is not None
        return self._now

    def _compute(self, t: float) -> float | None:
        if self._ended:
            return None
        estimate = self._estimator.estimate(t)
        if estimate.speed > 0.0:
            self._climbing = True
        elif self._climbing:  # the apogee: the filter is not valid after it
            self._ended = True
            return 0.0
        command = self._controller(estimate)
        if command is None:
            raise ConfigError(
                "the controller returned None: it must return the command (a missing `return`?)"
            )
        if not math.isfinite(command):
            raise ConfigError(
                f"the controller returned {command} at t = {t:g} s: the command must be a finite "
                "number (check a division by zero or a log of a negative number)"
            )
        return command

    def _send(self, t: float, command: float | None) -> None:
        if command is not None:
            self.command = command
            self.actuator.command(t, command)

    def _record(self, t: float) -> dict[str, float]:
        estimate = self._estimator.latest()
        nan = float("nan")
        row = {
            "t": t,
            "control_command": self.command,
            "estimated_height": nan if self._ended else estimate.height,
            "estimated_speed": nan if self._ended else estimate.speed,
            "actuator_force": 0.0,  # set by `force` at the first stage of the step
        }
        if hasattr(self.actuator, "extension"):
            row["airbrake_extension"] = float(self.actuator.extension(t))
        return row
