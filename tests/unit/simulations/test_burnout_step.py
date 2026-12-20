"""The step that starts at burnout must not burn propellant, and the flight lasts as long as the
scenario says."""

from __future__ import annotations

import tomllib
from pathlib import Path

import numpy as np
import pytest
from flight_helpers import run_along_rail

from rocket_physics.config.scenario import Scenario
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.numerics.grid import make_step_grid
from rocket_physics.simulations.flight import run_flight_from_scenario

DEMO = Path(__file__).resolve().parents[2] / "data" / "demo_rocket.toml"


def _fly(**integration: float):
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["integration"].update(integration)
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    scenario = Scenario.validate(data)
    return scenario, run_flight_from_scenario(scenario, registry)


@pytest.mark.parametrize("max_step", [0.01, 0.07, 0.3])
def test_burnout_leaves_exactly_the_dry_mass_for_any_step(max_step: float) -> None:
    scenario, result = _fly(max_step=max_step)
    assert result.trajectory.y[0, -1, 6] == pytest.approx(scenario.rocket.dry_mass, abs=1e-9)
    assert np.count_nonzero(result.trajectory.t == scenario.motor.burn_time) == 1


def test_the_step_that_starts_at_burnout_burns_nothing_in_a_plain_run() -> None:
    mdot, burn = 0.5, 2.0
    result = run_along_rail(
        make_step_grid(0.0, 5.0, max_step=0.1, extra_points=[burn]),
        mass=6.0,
        thrust=lambda t: 300.0 if t <= burn else 0.0,
        mass_flow_rate=lambda t: mdot if t <= burn else 0.0,
        rail_length=2.0,
        burnout_time=burn,
    )
    assert result.trajectory.y[0, -1, 6] == pytest.approx(6.0 - mdot * burn, abs=1e-9)


def test_the_flight_lasts_as_long_as_the_scenario_says() -> None:
    _, short = _fly(duration=3.0)
    assert short.trajectory.t[-1] == pytest.approx(3.0)
    _, long = _fly()
    assert long.trajectory.t[-1] <= 120.0
