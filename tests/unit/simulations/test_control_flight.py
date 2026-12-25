"""The control loop in a flight: sensors -> filter -> controller -> air brake, on the demo rocket
launched vertically in still air (free apogee about 2084 m above the pad)."""

from __future__ import annotations

import copy
import tomllib
from pathlib import Path
from typing import Any

import numpy as np
import pytest

import rocket_physics.api as api
from rocket_physics.actuators.interface import Loads, VehicleState
from rocket_physics.config.scenario import Scenario
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.estimation.vertical import VerticalEstimate
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.presentation import FlightInfo
from rocket_physics.simulations import scenario_control
from rocket_physics.simulations.flight import run_flight_from_scenario
from rocket_physics.types.results import SimulationResult

DEMO = Path(__file__).resolve().parents[3] / "examples" / "demo_rocket.toml"
G = 9.80665
FREE_APOGEE = 2084.2  # m above the pad, no brake
TARGET = 1950.0  # reachable: fully open brakes give about 1800 m

BRAKE = {
    "max_rate": 2.0,
    "drag": {
        "name": "linearized",
        "params": {"mach": [0.0, 0.6, 0.9], "slope": [0.35, 0.40, 0.55]},
    },
}
NOISY = {  # sensors at rates of their own
    "barometer": {"noise_std": 8.0, "sample_rate_hz": 25.0},
    "accelerometer": {"noise_std": 0.5, "bias_std": 0.3, "sample_rate_hz": 100.0},
}
NOISY_SAME_RATE = {  # sensors at the rate of the controller: fewer events, faster tests
    "barometer": {"noise_std": 8.0},
    "accelerometer": {"noise_std": 0.5, "bias_std": 0.3},
}


def _registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


def _data(control: dict[str, Any] | None = None, brake: bool = True, **integration: float) -> dict:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data.pop("dispersion")
    data["site"]["rail_elevation"] = 90.0
    data["environment"]["wind"] = {"name": "zero"}
    data["environment"]["atmosphere"] = {"name": "isa"}
    data["integration"].update({"max_step": 0.05, "duration": 30.0, **integration})
    if brake:
        data["airbrake"] = copy.deepcopy(BRAKE)
    data["control"].update(control or {})
    return data


def _apogee_law(**control: Any) -> dict[str, Any]:
    return {
        "law": "airbrake-target-apogee",
        "sample_rate_hz": 20.0,
        "gains": {"target_apogee": TARGET},
        **control,
    }


def _fly(data: dict, **kwargs: Any) -> SimulationResult:
    return run_flight_from_scenario(Scenario.validate(data), _registry(), **kwargs)


# -- no control: nothing changes -----------------------------------------------------------------


def test_a_brake_in_the_scenario_without_a_law_changes_nothing() -> None:
    plain = _fly(_data(brake=False))
    with_brake = _fly(_data())
    assert np.array_equal(plain.trajectory.y, with_brake.trajectory.y)
    assert not any(name.startswith(("control", "estimated")) for name in with_brake.trajectory.aux)


# -- the loop reaches the target -----------------------------------------------------------------


def test_with_ideal_sensors_the_apogee_is_within_half_a_metre_of_the_target() -> None:
    result = _fly(_data(_apogee_law(sample_rate_hz=50.0)))
    assert result.apogee_agl[0] == pytest.approx(TARGET, abs=0.5)
    assert result.apogee_agl[0] < FREE_APOGEE - 100.0


def test_a_target_below_what_the_brake_can_do_gives_the_fully_open_apogee() -> None:
    low = _fly(_data(_apogee_law(gains={"target_apogee": 1000.0})))
    fixed = _fly(
        _data({"law": "airbrake-fixed", "sample_rate_hz": 20.0, "gains": {"extension": 1.0}})
    )
    assert low.apogee_agl[0] == pytest.approx(fixed.apogee_agl[0], abs=0.5)


def test_a_target_above_the_free_apogee_never_opens_the_brake() -> None:
    result = _fly(_data(_apogee_law(gains={"target_apogee": 2500.0})))
    assert np.max(result.trajectory.aux["airbrake_extension"]) == 0.0
    assert result.apogee_agl[0] == pytest.approx(FREE_APOGEE, abs=0.5)


def test_the_loop_is_logged_against_the_truth() -> None:
    result = _fly(_data(_apogee_law(sample_rate_hz=50.0)))
    aux, trajectory = result.trajectory.aux, result.trajectory
    climbing = (trajectory.t > 5.0) & (trajectory.t < 15.0)
    true_height = -trajectory.y[0, :, 2]
    assert np.all(np.abs(aux["estimated_height"][0, climbing] - true_height[climbing]) < 2.0)
    assert np.all(aux["airbrake_extension"][0] <= aux["control_command"][0] + 1.0)


def test_the_loop_ends_at_the_estimated_apogee_and_the_brake_closes() -> None:
    result = _fly(_data(_apogee_law(sample_rate_hz=50.0), duration=60.0))
    aux, t = result.trajectory.aux, result.trajectory.t
    assert np.isnan(aux["estimated_speed"][0, -1])
    assert aux["control_command"][0, -1] == 0.0
    assert aux["airbrake_extension"][0, -1] == 0.0
    assert t[-1] == 60.0


# -- the loop sees only the estimate -------------------------------------------------------------


def test_the_controller_follows_what_the_sensors_say_not_the_truth(monkeypatch: Any) -> None:
    """Sensing that always reports a height above the target: the brake opens although the
    rocket is low."""

    class WrongSensing:
        def __init__(self, *args: Any) -> None:
            pass

        def accelerometer(self, start: Any) -> float:
            return 9.80665 + 1.0  # the filter hears 1 m/s^2 up

        def barometer(self, start: Any) -> float:
            return 70_000.0  # a pressure about 2400 m above the pad

        def pad_pressure(self) -> float:
            return 93_000.0

    monkeypatch.setattr(scenario_control, "VerticalSensing", WrongSensing)
    result = _fly(_data(_apogee_law()))
    trajectory = result.trajectory
    opened = trajectory.aux["control_command"][0] == 1.0
    assert opened.any()
    first = int(np.argmax(opened))
    assert -trajectory.y[0, first, 2] < 0.5 * TARGET  # the truth is still far below the target


def test_the_command_changes_only_when_a_result_arrives() -> None:
    result = _fly(_data(_apogee_law(sample_rate_hz=10.0, latency=0.03)))
    t, command = result.trajectory.t, result.trajectory.aux["control_command"][0]
    changed = t[1:][np.diff(command) != 0.0]
    steps = (changed - 0.03) * 10.0  # results arrive 0.03 s after a start, starts are k / 10
    assert len(changed) > 3
    assert np.all(np.abs(steps - np.round(steps)) < 1e-6)


# -- noise, step size, delay -----------------------------------------------------------------------


def test_noisy_sensors_reach_the_target_on_average() -> None:
    errors = [
        _fly({**_data(_apogee_law(**NOISY_SAME_RATE)), "seed": seed}).apogee_agl[0] - TARGET
        for seed in range(10)
    ]
    assert abs(np.mean(errors)) < 0.01 * TARGET
    assert np.std(errors) > 0.0  # each seed has its own noise


def test_the_same_seed_gives_the_same_flight_and_another_seed_another() -> None:
    first = _fly({**_data(_apogee_law(**NOISY_SAME_RATE)), "seed": 7})
    again = _fly({**_data(_apogee_law(**NOISY_SAME_RATE)), "seed": 7})
    other = _fly({**_data(_apogee_law(**NOISY_SAME_RATE)), "seed": 8})
    assert np.array_equal(first.trajectory.y, again.trajectory.y)
    assert not np.array_equal(
        first.trajectory.aux["estimated_height"], other.trajectory.aux["estimated_height"]
    )


def test_halving_the_step_barely_changes_the_apogee() -> None:
    coarse = _fly(_data(_apogee_law(**NOISY_SAME_RATE), max_step=0.05))
    fine = _fly(_data(_apogee_law(**NOISY_SAME_RATE), max_step=0.025))
    assert coarse.apogee_agl[0] == pytest.approx(fine.apogee_agl[0], abs=0.1)


def test_start_ahead_reduces_the_error_of_a_slow_controller() -> None:
    slow = _apogee_law(sample_rate_hz=5.0, latency=0.5)
    without = _fly(_data(slow)).apogee_agl[0] - TARGET
    ahead = _fly(_data({**slow, "start_ahead": True})).apogee_agl[0] - TARGET
    assert abs(ahead) < abs(without)


# -- the console section ---------------------------------------------------------------------------


def test_the_flight_info_has_a_control_section() -> None:
    controlled = FlightInfo(_fly(_data(_apogee_law(latency=0.1, **NOISY)))).data_control()
    assert controlled["rate"] == 20.0
    assert controlled["latency"] == 0.1
    assert controlled["accelerometer_rate"] == 100.0
    assert controlled["barometer_rate"] == 25.0
    assert 0.0 < controlled["max_extension"] <= 1.0
    assert controlled["height_error"] < 10.0
    free = FlightInfo(_fly(_data(brake=False))).data_control()
    assert free["rate"] is None and free["height_error"] is None


# -- parachute and brake -------------------------------------------------------------------------


def test_a_parachute_at_apogee_and_a_brake_land_in_order() -> None:
    data = _data(_apogee_law(), duration=200.0)
    data["recovery"] = {
        "parachutes": [{"drag_coefficient": 1.5, "area": 0.06, "open_at": "apogee", "delay": 1.0}]
    }
    result = _fly(data)
    kinds = [e.kind for e in result.events.events]
    assert kinds == ["rail_exit", "burnout", "apogee", "parachute_open", "ground_impact"]
    assert result.landings[0] is not None


# -- the force of the actuator in the history -----------------------------------------------------


def test_m_a_is_the_sum_of_the_forces_in_the_history_of_a_braked_flight() -> None:
    """Vertical flight in still air after burnout: `m a = -(D + D_brake + m g)`, all along Down."""
    data = _data(_apogee_law(sample_rate_hz=50.0), duration=40.0)
    result = _fly(data)
    history = api.flight_history(data, result)
    brake = history.actuator_force
    assert brake.max() > 20.0  # the brake really opened, and it is a large part of the drag
    apogee = next(e.time for e in result.events.events if e.kind == "apogee")
    coasting = (history.t > 4.0) & (history.t < apogee - 1.0)
    pull = history.mass * G + history.drag + brake  # N, downwards
    np.testing.assert_allclose(
        (history.mass * history.acceleration)[coasting], pull[coasting], rtol=1e-2
    )  # the brake moves between the samples, which a central difference smooths
    without_the_brake = history.mass * G + history.drag
    assert np.abs(without_the_brake - pull)[coasting].max() > 20.0  # so the test sees the brake


def test_the_history_has_no_actuator_force_without_control() -> None:
    data = _data(brake=False)
    history = api.flight_history(data, _fly(data))
    assert not history.actuator_force.any()


def test_your_own_actuator_force_is_logged_without_knowing_what_it_is() -> None:
    result = _fly(_data(brake=False), controller=lambda estimate: 5.0, actuator=BrakeForce())
    force = result.trajectory.aux["actuator_force"][0]
    assert force.max() == 5.0 and force[0] == 0.0  # the loop starts at burnout
    assert not np.isnan(force).any()


def test_an_actuator_is_told_the_real_mass() -> None:
    masses: list[float] = []

    class MassReader(BrakeForce):
        def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads:
            masses.append(float(vehicle.mass[0]))
            return super().loads(vehicle, state)

    _fly(_data(brake=False), controller=lambda estimate: 5.0, actuator=MassReader())
    assert not np.isnan(masses).any()
    assert masses[0] == pytest.approx(9.28)  # dry 8 kg + 1.28 kg propellant at ignition
    assert masses[-1] == pytest.approx(8.0, abs=1e-3)


# -- your own controller and actuator --------------------------------------------------------------


class BrakeForce:
    """A toy actuator: a push against the airflow that follows the command (newtons). The point
    mass takes only forces along its axis, so it cannot push sideways."""

    makes_moment = False
    max_step = np.inf

    def __init__(self) -> None:
        self._newtons = 0.0

    def command(self, t: float, value: float) -> None:
        self._newtons = value

    def reset(self) -> None:
        self._newtons = 0.0

    def initial_state(self, vehicle: VehicleState) -> np.ndarray:
        return np.zeros(0)

    def state_rate(self, vehicle: VehicleState, state: np.ndarray) -> np.ndarray:
        return np.zeros(0)

    def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads:
        speed = np.linalg.norm(vehicle.velocity_air, axis=-1, keepdims=True)
        along = np.divide(
            vehicle.velocity_air, speed, out=np.zeros_like(vehicle.velocity_air), where=speed > 0.0
        )
        force = -self._newtons * along
        return Loads(force=force, moment=np.zeros_like(force))


def test_your_own_controller_and_actuator_run_in_a_scenario_without_a_brake() -> None:
    seen: list[VerticalEstimate] = []

    def push_back(estimate: VerticalEstimate) -> float:
        seen.append(estimate)
        return 50.0

    result = _fly(_data(brake=False), controller=push_back, actuator=BrakeForce())
    assert len(seen) > 10
    assert result.apogee_agl[0] < FREE_APOGEE - 10.0  # it was pushed against the climb
    assert all(isinstance(e, VerticalEstimate) for e in seen)


def test_your_own_controller_can_command_the_brake_of_the_scenario() -> None:
    half = _fly(_data(), controller=lambda estimate: 0.5)
    assert half.apogee_agl[0] < FREE_APOGEE - 20.0


# -- refused -------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"law": "invented"}, "unknown control law"),
        ({"sensor": {"name": "noisy"}}, "sensor"),
        ({"actuator_limits": {"airbrake": 1.0}}, "limits"),
        ({"gains": {}}, "target_apogee"),
    ],
)
def test_a_bad_control_block_is_refused(change: dict, message: str) -> None:
    with pytest.raises(ConfigError, match=message):
        Scenario.validate(_data(_apogee_law(**change)))


def test_a_brake_law_without_a_brake_is_refused() -> None:
    with pytest.raises(ConfigError, match="airbrake"):
        Scenario.validate(_data(_apogee_law(), brake=False))


def test_a_different_integration_rate_is_refused() -> None:
    with pytest.raises(ConfigError, match="control_sample_rate_hz"):
        Scenario.validate(_data(_apogee_law(), control_sample_rate_hz=7.0))


def test_a_barometer_needs_an_atmosphere_with_pressure() -> None:
    data = _data(_apogee_law())
    data["environment"]["atmosphere"] = {"name": "constant", "params": {"density_kg_m3": 1.0}}
    with pytest.raises((ConfigError, ModelError)):
        _fly(data)


def test_a_flight_with_a_loop_is_one_member() -> None:
    with pytest.raises(ConfigError, match="one member"):
        _fly(_data(_apogee_law()), n_members=2)
