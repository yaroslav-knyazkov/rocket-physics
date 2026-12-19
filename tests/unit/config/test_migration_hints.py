"""Error text for a scenario written for the old schema (free-form geometry, no
`propellant_station`): it must say what to add, in which units, from which reference point, and
that the old keys are no longer read (QA-RP033-5). Also checks the worked example in the
migration note, `dev/docs/scenario-migration-stage4.md`, loads and validates.
"""

import re
import tomllib
from pathlib import Path

import pytest

from rocket_physics.config.scenario import Scenario
from rocket_physics.errors import ConfigError

DATA = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"
MIGRATION_NOTE = (
    Path(__file__).resolve().parents[3] / "dev" / "docs" / "scenario-migration-stage4.md"
)


def _demo() -> dict:
    return tomllib.loads(DATA.read_text(encoding="utf-8"))


def _message_for(data: dict) -> str:
    with pytest.raises(ConfigError) as caught:
        Scenario.validate(data)
    return str(caught.value)


def test_an_old_free_form_geometry_says_what_to_add_and_that_old_keys_are_unused() -> None:
    data = _demo()
    data["rocket"]["geometry"] = {"nose_length": 0.3, "body_length": 0.9, "fin_count": 4}
    message = _message_for(data)

    for table in ("nose", "forward_tube", "fins"):
        assert f"[rocket.geometry.{table}]" in message
    assert "metres aft of the nose tip" in message
    assert "no longer used" in message
    assert "nose_length" in message  # the old keys are named so the user can recognise them


def test_a_missing_propellant_station_says_its_unit_and_reference_point() -> None:
    data = _demo()
    del data["motor"]["propellant_station"]
    message = _message_for(data)

    assert "motor.propellant_station" in message
    assert "metres aft of the nose tip" in message


def test_a_valid_scenario_is_not_touched_by_the_hints() -> None:
    Scenario.validate(_demo())


def _example_from_note() -> dict:
    text = MIGRATION_NOTE.read_text(encoding="utf-8")
    block = re.search(r"```toml\n(.*?)```", text, flags=re.DOTALL)
    assert block is not None, "the migration note must contain one complete toml example"
    return tomllib.loads(block.group(1))


def test_the_complete_example_in_the_migration_note_validates() -> None:
    scenario = Scenario.validate(_example_from_note())
    assert scenario.rocket.geometry.total_length == pytest.approx(scenario.rocket.length)
    assert scenario.motor.propellant_station <= scenario.rocket.length
