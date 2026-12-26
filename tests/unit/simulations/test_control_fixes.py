"""Fixes after the QA of the control work (qa-report-control.md): a reused actuator or loop, the
start time, unreadable errors, unknown keys, and the log at the burnout sample."""

from __future__ import annotations

import copy
import tomllib
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from wheel_helpers import pyramid

from rocket_physics.actuators.airbrake import AirbrakeActuator
from rocket_physics.actuators.interface import Loads, VehicleState, reset_actuator
from rocket_physics.actuators.reaction_wheels import ReactionWheels
from rocket_physics.config.control import ControlSpec
from rocket_physics.config.scenario import Scenario
from rocket_physics.control.tasks import Scheduler, Task
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.control_loop import FlightControl, _Estimator
from rocket_physics.simulations.flight import run_flight_from_scenario
from rocket_physics.simulations.rotation import run_rotation
from rocket_physics.simulations.scenario_models import build_airbrake_drag, resolve_scenario_models

DEMO = Path(__file__).resolve().parents[3] / "examples" / "demo_rocket.toml"
BRAKE = {
    "max_rate": 2.0,
    "drag": {
        "name": "linearized",
        "params": {"mach": [0.0, 0.6, 0.9], "slope": [0.35, 0.40, 0.55]},
    },
}


def _registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


def _data(duration: float = 12.0, brake: bool = True, **control: Any) -> dict:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data.pop("dispersion")
    data["site"]["rail_elevation"] = 90.0
    data["environment"]["wind"] = {"name": "zero"}
    data["integration"].update({"max_step": 0.05, "duration": duration})
    if brake:
        data["airbrake"] = copy.deepcopy(BRAKE)
    data["control"].pop("sensor", None)
    data["control"].update({"law": "open-loop", "sample_rate_hz": 10.0, **control})
    return data


# -- D1: an actuator is reset at the start of a flight --------------------------------------------


def test_a_reused_airbrake_actuator_flies_the_same_flight_again() -> None:
    scenario, registry = Scenario.validate(_data()), _registry()
    models = resolve_scenario_models(scenario, registry)
    brake = build_airbrake_drag(scenario, registry, models.atmosphere)
    actuator = AirbrakeActuator(brake, scenario.rocket.reference_area, 2.0, 1.0)
    runs = [
        run_flight_from_scenario(scenario, registry, controller=lambda e: 1.0, actuator=actuator)
        for _ in range(2)
    ]
    assert np.array_equal(runs[0].trajectory.y, runs[1].trajectory.y)
    assert np.array_equal(
        runs[0].trajectory.aux["airbrake_extension"], runs[1].trajectory.aux["airbrake_extension"]
    )


def test_reset_closes_the_airbrake_and_forgets_the_last_command() -> None:
    scenario, registry = Scenario.validate(_data()), _registry()
    atmosphere = resolve_scenario_models(scenario, registry).atmosphere
    brake = build_airbrake_drag(scenario, registry, atmosphere)
    actuator = AirbrakeActuator(brake, 0.01, 2.0, 1.0)
    actuator.command(5.0, 1.0)
    assert actuator.extension(6.0) == 1.0
    actuator.reset()
    assert actuator.extension(0.0) == 0.0
    assert actuator.extension(6.0) == 0.0


def test_reaction_wheels_used_again_start_without_the_old_command() -> None:
    wheels = ReactionWheels(pyramid(4))
    inertia = wheels.body_inertia(np.diag([0.5, 0.8, 0.8]))
    t = np.linspace(0.0, 2.0, 201)
    start = dict(attitude0=np.array([1.0, 0.0, 0.0, 0.0]), rate0=np.zeros(3))
    fresh = run_rotation(inertia, ReactionWheels(pyramid(4)), t, None, **start)
    run_rotation(inertia, wheels, t, lambda t, w: np.array([0.0, 0.01, 0.0]), **start)
    again = run_rotation(inertia, wheels, t, None, **start)
    assert np.array_equal(fresh.rate, again.rate)
    assert np.array_equal(fresh.state, again.state)


# -- D4: a loop serves one flight -----------------------------------------------------------------


def test_a_flight_control_used_for_a_second_flight_is_refused(monkeypatch: Any) -> None:
    from rocket_physics.simulations import flight as flight_module

    built: list[FlightControl] = []
    real = flight_module.control_from_scenario

    def keep(*args: Any) -> FlightControl | None:
        control = real(*args)
        assert control is not None
        built.append(control)
        return control

    monkeypatch.setattr(flight_module, "control_from_scenario", keep)
    scenario, registry = Scenario.validate(_data(duration=6.0)), _registry()
    run_flight_from_scenario(scenario, registry, controller=lambda e: 0.5)
    again = built[0]
    again.times(6.0)
    with pytest.raises(ConfigError, match="one flight"):
        for t in (0.0, 0.1):
            again.before_step(_start(t))


def _start(t: float) -> Any:
    from rocket_physics.simulations.march import StepStart

    y = np.zeros((1, 7))
    return StepStart(t, y, np.array([True]), lambda: np.zeros((1, 7)))


# -- D2, D3: the start time ---------------------------------------------------------------------


def test_a_negative_start_time_is_refused_by_name() -> None:
    law = {"law": "airbrake-fixed", "gains": {"extension": 1.0, "start_time": -1.0}}
    with pytest.raises(ConfigError, match="start_time"):
        Scenario.validate(_data(**law))


def test_a_start_time_that_is_not_a_number_is_refused() -> None:
    law = {"law": "airbrake-fixed", "gains": {"extension": 1.0, "start_time": float("nan")}}
    with pytest.raises(ConfigError, match="start_time"):
        Scenario.validate(_data(**law))


def test_a_task_that_starts_before_zero_is_refused() -> None:
    task = Task("t", 10.0, run=lambda t: t, publish=lambda t, r: None, start_time=-1.0)
    with pytest.raises(ConfigError, match="start_time"):
        Scheduler([task], 10.0)


# -- M1: a rocket that never left the rail has no exit speed --------------------------------------


def test_the_rail_exit_speed_is_absent_for_a_rocket_held_on_the_rail() -> None:
    data = _data(duration=3.0)
    data["site"]["rail_elevation"] = 85.0  # a vertical rail has no side load, so no friction
    data["site"]["rail_friction"] = 200.0  # holds the rocket on the rail
    result = run_flight_from_scenario(Scenario.validate(data), _registry())
    assert result.apogee_agl[0] == 0.0
    assert "rail_exit_speed" not in result.metrics


# -- M2: the log at the burnout sample ------------------------------------------------------------


def test_the_log_at_the_burnout_sample_is_that_sample_not_the_step_before() -> None:
    law = {"law": "airbrake-fixed", "gains": {"extension": 0.0}, "sample_rate_hz": 20.0}
    result = run_flight_from_scenario(Scenario.validate(_data(duration=6.0, **law)), _registry())
    t, aux = result.trajectory.t, result.trajectory.aux
    burnout = int(np.argmin(np.abs(t - 3.2)))
    true_height = -result.trajectory.y[0, :, 2]
    assert abs(aux["estimated_height"][0, burnout] - true_height[burnout]) < 2.0


# -- F2: a barometer without noise still has a spread ---------------------------------------------


def test_the_height_spread_has_a_floor_when_the_barometer_has_no_noise() -> None:
    spec = ControlSpec.model_validate({"law": "open-loop", "sample_rate_hz": 10.0})
    estimator = _Estimator(spec, 101325.0, np.pi / 2)
    estimator.accelerometer(0.0, 9.80665)
    estimator.accelerometer(0.1, 9.80665)
    estimator.barometer(0.1, 101325.0)
    assert estimator.latest().height_std > 0.0


def test_the_floor_is_too_small_to_move_an_ideal_sensor_flight() -> None:
    result = run_flight_from_scenario(
        Scenario.validate(
            _data(
                duration=30.0,
                law="airbrake-target-apogee",
                sample_rate_hz=50.0,
                gains={"target_apogee": 1950.0},
            )
        ),
        _registry(),
    )
    assert result.apogee_agl[0] == pytest.approx(1950.0, abs=0.05)  # was 0.09 off with no floor


# -- M3, M4: readable errors from your own controller and actuator ---------------------------------


class _Memoryless:
    """An actuator that remembers nothing between steps: no `reset` at all."""

    makes_moment = False
    max_step = np.inf

    def __init__(self, shape: tuple[int, ...]) -> None:
        self._shape = shape

    def command(self, t: float, value: float) -> None:
        pass

    def initial_state(self, vehicle: VehicleState) -> np.ndarray:
        return np.zeros(0)

    def state_rate(self, vehicle: VehicleState, state: np.ndarray) -> np.ndarray:
        return np.zeros(0)

    def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads:
        force = np.zeros(self._shape)
        return Loads(force=force, moment=np.zeros_like(force))


class _Push(_Memoryless):
    def reset(self) -> None:
        pass


def test_a_controller_that_returns_nothing_is_named() -> None:
    def forgot(estimate: Any) -> None:
        pass

    with pytest.raises(ConfigError, match="returned None"):
        run_flight_from_scenario(
            Scenario.validate(_data(brake=False)),
            _registry(),
            controller=forgot,  # type: ignore[arg-type]
            actuator=_Push((1, 3)),
        )


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), -float("inf")])
def test_a_controller_that_returns_a_non_finite_number_is_named_with_the_time(bad: float) -> None:
    with pytest.raises(ConfigError, match=rf"returned {bad}.*t = \d"):
        run_flight_from_scenario(
            Scenario.validate(_data(brake=False)),
            _registry(),
            controller=lambda e: bad,
            actuator=_Push((1, 3)),
        )


def test_an_actuator_without_reset_flies_in_the_control_loop() -> None:
    result = run_flight_from_scenario(
        Scenario.validate(_data(brake=False)),
        _registry(),
        controller=lambda e: 0.5,
        actuator=_Memoryless((1, 3)),
    )
    assert result.apogee_agl[0] > 0.0


def test_an_actuator_without_reset_runs_in_a_rotation() -> None:
    class Free(_Memoryless):
        makes_moment = True

    t = np.linspace(0.0, 0.5, 6)
    result = run_rotation(
        np.eye(3),
        Free((3,)),  # type: ignore[arg-type]
        t,
        None,
        attitude0=np.array([1.0, 0.0, 0.0, 0.0]),
        rate0=np.zeros(3),
    )
    assert np.all(result.rate == 0.0)


def test_reset_is_called_when_the_actuator_has_one() -> None:
    calls: list[int] = []

    class Remembers(_Push):
        def reset(self) -> None:
            calls.append(1)

    reset_actuator(Remembers((1, 3)))
    assert calls == [1]


def test_an_actuator_force_of_the_wrong_shape_is_named() -> None:
    with pytest.raises(ModelError, match=r"shape \(1, 3\)"):
        run_flight_from_scenario(
            Scenario.validate(_data(brake=False)),
            _registry(),
            controller=lambda e: 1.0,
            actuator=_Push((3,)),
        )


# -- M7: unknown keys are refused by name, with the allowed ones ----------------------------------


def test_an_unknown_sensor_key_is_refused_and_the_allowed_ones_listed() -> None:
    data = _data(accelerometer={"noise": 1.0})
    with pytest.raises(ConfigError, match=r"noise.*allowed.*noise_std"):
        Scenario.validate(data)


def test_an_unknown_control_key_is_refused() -> None:
    with pytest.raises(ConfigError, match=r"latancy.*allowed.*latency"):
        Scenario.validate(_data(latancy=0.1))


def test_an_unknown_airbrake_key_is_refused() -> None:
    data = _data()
    data["airbrake"]["max_speed"] = 3.0
    with pytest.raises(ConfigError, match=r"max_speed.*allowed.*max_rate"):
        Scenario.validate(data)


def test_an_unknown_gain_is_refused() -> None:
    law = {"law": "airbrake-fixed", "gains": {"extension": 1.0, "start_tme": 3.0}}
    with pytest.raises(ConfigError, match=r"start_tme.*allowed.*start_time"):
        Scenario.validate(_data(**law))


def test_an_unknown_brake_drag_parameter_is_refused() -> None:
    data = _data()
    data["airbrake"]["drag"]["params"]["slop"] = [0.1, 0.1, 0.1]
    scenario, registry = Scenario.validate(data), _registry()
    atmosphere = resolve_scenario_models(scenario, registry).atmosphere
    with pytest.raises(ConfigError, match=r"(?s)slop.*allowed.*slope"):
        build_airbrake_drag(scenario, registry, atmosphere)
