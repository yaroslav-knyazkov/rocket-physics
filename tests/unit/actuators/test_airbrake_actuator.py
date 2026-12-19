"""The air brake as an actuator: drag along the airflow, limited rate, no side effects."""

from __future__ import annotations

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from rocket_physics.actuators.airbrake import AirbrakeActuator
from rocket_physics.actuators.interface import Actuator, VehicleState
from rocket_physics.models.aerodynamics.airbrake import ConstantAirbrake, ConstantAirbrakeConfig

RHO, AREA = 1.1, 0.01


def _brake(max_rate: float = 2.0) -> AirbrakeActuator:
    drag = ConstantAirbrake(ConstantAirbrakeConfig(delta_cd=0.5))
    return AirbrakeActuator(drag, AREA, max_rate)


def _vehicle(t: float, velocity: list[float]) -> VehicleState:
    return VehicleState(
        t=t,
        velocity_air=np.array(velocity, dtype=float),
        mass=np.array(8.0),
        density=np.array(RHO),
        mach=np.array(0.3),
        alpha=np.array(0.0),
    )


def test_it_fits_the_actuator_contract() -> None:
    brake: Actuator = _brake()
    assert not brake.makes_moment
    assert brake.max_step == np.inf
    assert brake.initial_state(_vehicle(0.0, [0, 0, -100])).size == 0


def test_a_closed_brake_gives_exactly_zero_force_and_moment() -> None:
    loads = _brake().loads(_vehicle(1.0, [30.0, -5.0, -100.0]), np.zeros(0))
    assert np.array_equal(loads.force, np.zeros(3))
    assert np.array_equal(loads.moment, np.zeros(3))


def test_force_is_drag_against_the_airflow() -> None:
    brake = _brake(max_rate=1e9)
    brake.command(0.0, 1.0)
    velocity = np.array([30.0, 0.0, -40.0])  # 50 m/s, climbing
    loads = brake.loads(_vehicle(1.0, list(velocity)), np.zeros(0))
    drag = 0.5 * RHO * 50.0**2 * AREA * 0.5
    assert loads.force == pytest.approx(-drag * velocity / 50.0)


def test_the_force_follows_the_rate_limited_extension() -> None:
    brake = _brake(max_rate=2.0)
    brake.command(0.0, 1.0)
    half = brake.loads(_vehicle(0.25, [0, 0, -100.0]), np.zeros(0)).force
    full = brake.loads(_vehicle(0.5, [0, 0, -100.0]), np.zeros(0)).force
    assert half == pytest.approx(0.5 * full)


def test_asking_for_the_loads_twice_gives_the_same_answer() -> None:
    brake = _brake()
    brake.command(0.0, 1.0)
    vehicle = _vehicle(0.3, [0, 0, -80.0])
    first = brake.loads(vehicle, np.zeros(0))
    assert np.array_equal(first.force, brake.loads(vehicle, np.zeros(0)).force)


def test_standing_still_gives_no_force_and_no_division_by_zero() -> None:
    brake = _brake(max_rate=1e9)
    brake.command(0.0, 1.0)
    assert np.array_equal(brake.loads(_vehicle(1.0, [0, 0, 0]), np.zeros(0)).force, np.zeros(3))


def test_vertical_coast_with_a_fixed_extension_reaches_the_analytic_apogee() -> None:
    """Body drag `C_D0` plus the brake's push, at constant density: apogee `ln(1+k v^2/g)/(2k)`."""
    mass, g, v0, cd0, ext = 8.0, 9.80665, 200.0, 0.5, 0.6
    brake = _brake(max_rate=1e9)
    brake.command(0.0, ext)

    def rate(t: float, y: np.ndarray) -> list[float]:
        up = y[1]  # NED: velocity_air points down when climbing
        body = -0.5 * RHO * AREA * cd0 * up * abs(up) / mass
        push = brake.loads(_vehicle(t, [0, 0, -up]), np.zeros(0)).force[2]  # NED, Down positive
        return [up, -g + body - push / mass]

    def apogee(t: float, y: np.ndarray) -> float:
        return y[1]

    apogee.terminal = True  # type: ignore[attr-defined]
    run = solve_ivp(rate, [0, 60], [0.0, v0], events=apogee, rtol=1e-11, atol=1e-11)
    k = RHO * AREA * (cd0 + 0.5 * ext) / (2 * mass)
    assert run.y_events[0][0][0] == pytest.approx(np.log(1 + k * v0**2 / g) / (2 * k), rel=1e-8)
