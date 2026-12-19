"""The optional `recovery` block of the scenario: parachutes, additive to schema version 2."""

from __future__ import annotations

import tomllib
from pathlib import Path
from typing import Any

import pytest

from rocket_physics.config.recovery import Parachute, Recovery
from rocket_physics.config.scenario import Scenario
from rocket_physics.errors import ConfigError

DEMO = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"


def _demo() -> dict[str, Any]:
    return tomllib.loads(DEMO.read_text(encoding="utf-8"))


def test_a_scenario_without_the_block_is_valid_and_has_no_recovery() -> None:
    scenario = Scenario.validate(_demo())
    assert scenario.recovery is None
    assert scenario.schema_version == 2


def test_a_scenario_with_a_drogue_and_a_main_is_valid() -> None:
    data = _demo()
    data["recovery"] = {
        "parachutes": [
            {"drag_coefficient": 0.8, "area": 0.3, "open_at": "apogee", "delay": 1.5},
            {"drag_coefficient": 1.5, "area": 2.0, "open_at": "height", "height": 150.0},
        ]
    }
    scenario = Scenario.validate(data)
    assert isinstance(scenario.recovery, Recovery)
    drogue, main = scenario.recovery.parachutes
    assert drogue.cd_area == pytest.approx(0.24)
    assert main.open_at == "height" and main.height == 150.0
    assert Scenario.model_validate_json(scenario.model_dump_json()) == scenario  # round trip


def test_the_json_schema_lists_the_block() -> None:
    assert "recovery" in Scenario.json_schema()["properties"]


@pytest.mark.parametrize(
    "bad",
    [
        {"drag_coefficient": 1.0, "area": 1.0, "open_at": "height"},  # no height
        {"drag_coefficient": 1.0, "area": 1.0, "open_at": "height", "height": 100, "delay": 1.0},
        {"drag_coefficient": 1.0, "area": 1.0, "open_at": "apogee", "height": 100.0},
        {"drag_coefficient": 1.0, "area": 1.0, "delay": -1.0},
        {"drag_coefficient": 0.0, "area": 1.0},
        {"drag_coefficient": 1.0, "area": float("inf")},
        {"drag_coefficient": 1.0, "area": 1.0, "open_at": "sometime"},
    ],
)
def test_an_inconsistent_parachute_is_refused(bad: dict[str, Any]) -> None:
    with pytest.raises(ConfigError):
        Parachute.validate(bad)


def test_an_empty_parachute_list_is_refused() -> None:
    with pytest.raises(ConfigError):
        Recovery.validate({"parachutes": []})
