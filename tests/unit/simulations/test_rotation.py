"""Rotation runs with reaction wheels: one axis first, then free bodies with skew wheels."""

from __future__ import annotations

import numpy as np
import pytest
from scipy.integrate import solve_ivp
from wheel_helpers import pyramid

from rocket_physics.actuators.airbrake import AirbrakeActuator
from rocket_physics.actuators.interface import Loads, VehicleState
from rocket_physics.actuators.reaction_wheels import ReactionWheels
from rocket_physics.config.sensors import SensorSpec
from rocket_physics.errors import ConfigError
from rocket_physics.models.actuation.reaction_wheel import Wheel
from rocket_physics.models.aerodynamics.airbrake import ConstantAirbrake, ConstantAirbrakeConfig
from rocket_physics.models.sensors.noisy import NoisySensor, sensor_rng
from rocket_physics.simulations.rotation import run_rotation

IDENTITY = np.array([1.0, 0.0, 0.0, 0.0])
X = np.array([1.0, 0.0, 0.0])


def x_wheel(**kwargs: float) -> ReactionWheels:
    values = {"inertia": 0.01, "max_torque": 0.05, "max_speed": 1000.0, **kwargs}
    return ReactionWheels([Wheel(**values)])


# -- D.2: one wheel, one axis ------------------------------------------------------------------


def test_a_wheel_spun_up_from_rest_turns_the_body_the_other_way() -> None:
    """`omega = -J Omega / inertia`: a positive motor command gives a negative body rate."""
    wheels, inertia = x_wheel(), np.diag([0.5, 0.8, 0.8])
    body = wheels.body_inertia(inertia)
    u, t = 0.02, np.linspace(0.0, 3.0, 301)
    run = run_rotation(body, wheels, t, lambda t, w: -u * X, attitude0=IDENTITY, rate0=np.zeros(3))
    omega, h = run.rate[-1, 0], run.state[-1, 0]
    wheel_speed = h / 0.01 - omega
    assert omega < 0.0
    assert omega == pytest.approx(-0.01 * wheel_speed / 0.5, rel=1e-12)
    # and in closed form: I_b omega' = -u, Omega' = u/J + u/I_b
    assert omega == pytest.approx(-u * 3.0 / body[0, 0], rel=1e-12)
    assert wheel_speed == pytest.approx(u * 3.0 * (1 / 0.01 + 1 / body[0, 0]), rel=1e-12)


def test_momentum_of_body_plus_wheel_is_constant_with_friction_on() -> None:
    wheels, inertia = x_wheel(friction=2e-4), np.diag([0.5, 0.8, 0.8])
    body = wheels.body_inertia(inertia)
    t = np.linspace(0.0, 5.0, 2001)
    run = run_rotation(
        body,
        wheels,
        t,
        lambda t, w: -0.02 * np.sin(2 * t) * X,
        attitude0=IDENTITY,
        rate0=np.array([0.7, 0.0, 0.0]),
    )
    momentum = body[0, 0] * run.rate[:, 0] + run.state[:, 0]
    assert np.abs(momentum - momentum[0]).max() <= 1e-12 * abs(momentum[0])


def test_at_its_speed_limit_the_wheel_stops_helping() -> None:
    """A steady external torque is cancelled until the wheel is full; then the body accelerates as
    `M / inertia` and the wheel speed stays below its limit."""
    wheels, inertia = x_wheel(max_speed=100.0), np.diag([0.5, 0.8, 0.8])
    body, torque = wheels.body_inertia(inertia), 0.04
    t = np.arange(0.0, 80.0, 0.02)
    run = run_rotation(
        body,
        wheels,
        t,
        lambda t, w: -50.0 * w,
        attitude0=IDENTITY,
        rate0=np.zeros(3),
        external_torque=lambda t: torque * X,
    )
    wheel_speed = run.state[:, 0] / 0.01 - run.rate[:, 0]
    assert wheel_speed.max() <= 100.0 * (1 + 1e-6)
    assert wheel_speed[-1] > 99.0  # it is full
    late = (run.rate[-1, 0] - run.rate[-501, 0]) / (t[-1] - t[-501])
    assert late == pytest.approx(torque / 0.5, rel=2e-2)


def test_a_step_longer_than_the_motor_fade_out_is_refused() -> None:
    wheels = x_wheel()  # fade-out time 0.01 * 0.05 * 1000 / 0.05 = 10 s
    with pytest.raises(ConfigError):
        run_rotation(
            np.eye(3), wheels, np.array([0.0, 10.0]), attitude0=IDENTITY, rate0=np.zeros(3)
        )


# -- D.3: n wheels, free body --------------------------------------------------------------------


def _spd(rng: np.random.Generator) -> np.ndarray:
    a = rng.standard_normal((3, 3))
    return 0.5 * np.eye(3) + 0.1 * (a @ a.T)


def test_momentum_in_ned_is_constant_with_skew_wheels_and_running_motors() -> None:
    rng = np.random.default_rng(8)
    wheels = ReactionWheels(
        [Wheel(2e-3, 0.05, 600.0, friction=1e-4, axis=w.axis) for w in pyramid(4)],
        wheel_speed0=rng.uniform(-100.0, 100.0, 4),
    )
    body = wheels.body_inertia(_spd(rng))
    q0 = rng.standard_normal(4)
    q0 /= np.linalg.norm(q0)
    t = np.linspace(0.0, 4.0, 4001)

    def controller(t: float, rate: np.ndarray) -> np.ndarray:
        return -0.01 * rate + 0.005 * np.array([np.sin(3 * t), np.cos(2 * t), 1.0])

    run = run_rotation(body, wheels, t, controller, attitude0=q0, rate0=rng.standard_normal(3))
    momentum = np.array(
        [wheels.momentum_ned(q, w, h, body) for q, w, h in zip(run.attitude, run.rate, run.state)]
    )
    assert np.abs(run.state[-1] - run.state[0]).max() > 0.01  # the motors really worked
    assert np.abs(momentum - momentum[0]).max() <= 1e-9 * np.linalg.norm(momentum[0])


def test_the_gyroscopic_term_turns_the_sideways_rate_about_plus_x() -> None:
    """Symmetric body, frictionless wheel on its axis, no command: constant `h`, and the sideways
    rate turns about `+x` at `lambda = ((I_a - I_t) p + h) / I_t`."""
    wheels = ReactionWheels([Wheel(0.02, 0.05, 1000.0)], wheel_speed0=np.array([40.0]))
    body = wheels.body_inertia(np.diag([0.4, 0.9, 0.9]))
    p, side = 1.5, 0.3
    h = 0.02 * (40.0 + p)
    lam = ((body[0, 0] - body[1, 1]) * p + h) / body[1, 1]
    t = np.linspace(0.0, 2.0, 2001)
    run = run_rotation(body, wheels, t, attitude0=IDENTITY, rate0=np.array([p, side, 0.0]))
    assert run.state[:, 0] == pytest.approx(np.full(len(t), h), rel=1e-12)
    assert run.rate[:, 1] == pytest.approx(side * np.cos(lam * t), abs=1e-9)
    assert run.rate[:, 2] == pytest.approx(side * np.sin(lam * t), abs=1e-9)


def test_four_pyramid_wheels_damp_a_tumble_and_keep_the_momentum() -> None:
    rng = np.random.default_rng(2)
    wheels = ReactionWheels([Wheel(5e-3, 0.2, 800.0, axis=w.axis) for w in pyramid(4)])
    body = wheels.body_inertia(_spd(rng))
    t = np.linspace(0.0, 30.0, 3001)
    run = run_rotation(
        body, wheels, t, lambda t, w: -0.5 * w, attitude0=IDENTITY, rate0=np.array([1.0, -0.5, 0.8])
    )
    assert np.linalg.norm(run.rate[-1]) < 1e-3 * np.linalg.norm(run.rate[0])


def test_a_gyro_is_what_the_controller_sees() -> None:
    seen: list[np.ndarray] = []

    def controller(t: float, rate: np.ndarray) -> np.ndarray:
        seen.append(rate)
        return np.zeros(3)

    gyro = NoisySensor(SensorSpec(bias=0.5), sensor_rng(1, "gyro"), shape=(3,))
    run_rotation(
        np.eye(3),
        x_wheel(),
        np.linspace(0.0, 0.1, 3),
        controller,
        attitude0=IDENTITY,
        rate0=np.zeros(3),
        gyro=gyro,
    )
    assert seen[0] == pytest.approx([0.5, 0.5, 0.5])


# -- any actuator -----------------------------------------------------------------------------


class ConstantMoment:
    """A toy actuator written for this test: a constant moment about y and a constant side force."""

    makes_moment = True
    max_step = np.inf

    def command(self, t: float, value: object) -> None: ...

    def reset(self) -> None: ...

    def initial_state(self, vehicle: VehicleState) -> np.ndarray:
        return np.zeros(0)

    def state_rate(self, vehicle: VehicleState, state: np.ndarray) -> np.ndarray:
        return np.zeros(0)

    def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads:
        return Loads(force=np.array([0.0, 1.0, 0.0]), moment=np.array([0.0, 0.2, 0.0]))


def test_the_rotation_run_takes_any_actuator_with_a_moment() -> None:
    inertia = np.diag([0.1, 0.5, 0.6])
    t = np.linspace(0.0, 2.0, 201)
    run = run_rotation(inertia, ConstantMoment(), t, attitude0=IDENTITY, rate0=np.zeros(3))
    assert run.rate[:, 1] == pytest.approx(0.2 / 0.5 * t, rel=1e-12)
    assert run.state.shape == (201, 0)


def test_a_brake_in_the_rotation_run_changes_nothing() -> None:
    brake = AirbrakeActuator(ConstantAirbrake(ConstantAirbrakeConfig(delta_cd=0.5)), 0.01, 2.0)
    t = np.linspace(0.0, 1.0, 11)
    rate0 = np.array([0.1, 0.2, 0.3])
    run = run_rotation(np.eye(3), brake, t, attitude0=IDENTITY, rate0=rate0)
    assert run.rate == pytest.approx(np.tile(rate0, (11, 1)), abs=1e-14)


def test_solve_ivp_agrees_with_the_run_for_a_wheel_free_tumble() -> None:
    inertia = np.diag([0.1, 0.5, 0.6])
    omega0 = np.array([2.0, 0.1, 0.1])
    t = np.linspace(0.0, 3.0, 3001)
    run = run_rotation(inertia, ConstantMoment(), t, attitude0=IDENTITY, rate0=omega0)
    ref = solve_ivp(
        lambda _, w: np.linalg.solve(inertia, np.array([0.0, 0.2, 0.0]) - np.cross(w, inertia @ w)),
        [0, 3],
        omega0,
        t_eval=t,
        rtol=1e-12,
        atol=1e-12,
    )
    assert run.rate == pytest.approx(ref.y.T, abs=1e-8)
