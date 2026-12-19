"""The `recovery` block run through the scenario entry point, and the landings of a scenario
without it against the numbers the code gave before the ground stop (linear interpolation between
samples)."""

from __future__ import annotations

import tomllib
from pathlib import Path
from typing import Any

import pytest

from rocket_physics.config.scenario import Scenario
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight_from_scenario

DEMO = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"


def _run(recovery: dict[str, Any] | None = None, max_step: float = 0.01):
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["integration"]["max_step"] = max_step
    if recovery is not None:
        data["recovery"] = recovery
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return run_flight_from_scenario(Scenario.validate(data), registry, flight_duration_s=60.0)


def test_a_parachute_in_the_scenario_opens_at_apogee_and_slows_the_landing() -> None:
    ballistic = _run()
    chute = _run({"parachutes": [{"drag_coefficient": 1.5, "area": 0.5, "delay": 1.0}]})
    kinds = [e.kind for e in chute.events.events]
    assert kinds == ["rail_exit", "burnout", "apogee", "parachute_open", "ground_impact"]
    opened = next(e.time for e in chute.events.events if e.kind == "parachute_open")
    apogee = next(e.time for e in chute.events.events if e.kind == "apogee")
    assert opened == pytest.approx(apogee + 1.0, abs=1e-9)
    assert chute.landings[0].speed < 0.5 * ballistic.landings[0].speed
    assert chute.landings[0].time > ballistic.landings[0].time


# Landings of the demo scenario before the ground stop (interpolated between samples). The new
# ones are bisected; the differences are the old interpolation error, which shrinks with the step.
PREVIOUS = {
    0.1: {"time": 7.924717371115085, "east": 28.303014344906618, "speed": 33.44652298475507},
    0.01: {"time": 7.924986606637735, "east": 28.30505514397421, "speed": 33.44979191446597},
}


@pytest.mark.parametrize(("max_step", "tolerance"), [(0.1, 3e-3), (0.01, 4e-5)])
def test_a_scenario_without_a_parachute_lands_where_it_did_before(
    max_step: float, tolerance: float
) -> None:
    landing = _run(max_step=max_step).landings[0]
    assert landing is not None
    previous = PREVIOUS[max_step]
    assert landing.time == pytest.approx(previous["time"], abs=tolerance)
    assert landing.east == pytest.approx(previous["east"], abs=tolerance)
    assert landing.speed == pytest.approx(previous["speed"], abs=tolerance)
