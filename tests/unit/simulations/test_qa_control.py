"""QA checks of the control work (qa-report-control.md): odd rates over a long flight, the skip
rule, and two defects found (kept as strict xfails so they flip when fixed)."""

from __future__ import annotations

import copy
import math
import tomllib
from pathlib import Path

import numpy as np
import pytest

from rocket_physics.actuators.airbrake import AirbrakeActuator
from rocket_physics.config.scenario import Scenario
from rocket_physics.control.tasks import Scheduler, Task
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight_from_scenario
from rocket_physics.simulations.scenario_models import build_airbrake_drag, resolve_scenario_models

DEMO = Path(__file__).resolve().parents[3] / "examples" / "demo_rocket.toml"
BRAKE = {
    "max_rate": 2.0,
    "drag": {
        "name": "linearized",
        "params": {"mach": [0.0, 0.6, 0.9], "slope": [0.35, 0.40, 0.55]},
    },
}


def _task(rate: float, latency: float = 0.0, start: float = 0.0) -> Task:
    return Task(
        "t", rate, run=lambda t: t, publish=lambda t, r: None, latency=latency, start_time=start
    )


@pytest.mark.parametrize("rate", [7.0, 33.3, 10.0, 100.0, 99.99, 1 / 3, 13.0])
@pytest.mark.parametrize("start", [0.0, 3.2, 3.2000000000000006])
def test_starts_are_exactly_k_over_rate_for_120_s(rate: float, start: float) -> None:
    times = np.array(Scheduler([_task(rate, start=start)], 120.0).times)
    expected = start + np.arange(int(math.floor((120.0 - start) * rate + 1e-9)) + 1) / rate
    assert np.array_equal(times, expected)


@pytest.mark.parametrize("rate, latency", [(7.0, 0.5), (33.3, 0.1), (10.0, 0.25), (3.0, 0.7)])
def test_a_start_inside_the_latency_is_skipped(rate: float, latency: float) -> None:
    scheduler = Scheduler([_task(rate, latency, 3.2)], 30.0)
    starts = [e.time for e in scheduler._events if not e.publishes]
    busy, expected = -1e9, []
    for k in range(int((30.0 - 3.2) * rate + 1e-9) + 1):
        start = 3.2 + k / rate
        if start >= busy - 1e-9:
            expected.append(start)
            busy = start + latency
    assert np.allclose(starts, expected, atol=1e-12, rtol=0.0)


def _flight_data(duration: float) -> dict:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data.pop("dispersion")
    data["site"]["rail_elevation"] = 90.0
    data["environment"]["wind"] = {"name": "zero"}
    data["integration"].update({"max_step": 0.05, "duration": duration})
    data["airbrake"] = copy.deepcopy(BRAKE)
    data["control"].pop("sensor", None)
    data["control"].update(
        {"law": "airbrake-fixed", "sample_rate_hz": 10.0, "gains": {"extension": 1.0}}
    )
    return data


def _registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


@pytest.mark.xfail(
    strict=True, reason="QA D1: an AirbrakeActuator used in a second flight keeps its clock"
)
def test_an_airbrake_actuator_reused_in_a_second_flight_starts_closed() -> None:
    data = _flight_data(12.0)  # the loop is still on when the flight ends
    scenario, registry = Scenario.validate(data), _registry()
    models = resolve_scenario_models(scenario, registry)
    brake = build_airbrake_drag(scenario, registry, models.atmosphere)
    actuator = AirbrakeActuator(brake, scenario.rocket.reference_area, 2.0, 1.0)
    run_flight_from_scenario(scenario, registry, controller=lambda e: 1.0, actuator=actuator)
    second = run_flight_from_scenario(
        scenario, registry, controller=lambda e: 1.0, actuator=actuator
    )
    extension = second.trajectory.aux["airbrake_extension"][0]
    assert extension.min() >= 0.0 and extension.max() <= 1.0


@pytest.mark.xfail(strict=True, reason="QA D2: gains.start_time = 0 silently switches the loop off")
def test_a_controller_start_time_of_zero_still_controls() -> None:
    data = _flight_data(30.0)
    data["control"].update(
        {
            "law": "airbrake-target-apogee",
            "gains": {"target_apogee": 1950.0, "start_time": 0.0},
        }
    )
    result = run_flight_from_scenario(Scenario.validate(data), _registry())
    assert result.apogee_agl[0] < 2000.0  # free apogee is 2084 m
