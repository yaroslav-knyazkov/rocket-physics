"""rocket_physics.api: Seam 1 (§6.2) -- the only module a non-core caller may import. Catalogue
(`list_models`, `list_simulations`, `list_optimizations`), execution (`validate`,
`run_simulation`) and extension (`register_model`).
"""

from __future__ import annotations

import importlib
import json
import tomllib
from pathlib import Path

import pydantic
import pytest

import rocket_physics.api as api
from rocket_physics.errors import ConfigError
from rocket_physics.types.results import SimulationResult

DEMO_ROCKET_TOML = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"


def _load_demo_rocket() -> dict:
    return tomllib.loads(DEMO_ROCKET_TOML.read_text(encoding="utf-8"))


@pytest.fixture(autouse=True)
def _fresh_api_registries():
    """Each test gets an unpopulated, freshly-lazily-initialised api.py -- the same
    `importlib.reload` idiom `tests/unit/models/test_registry.py` uses, so `register_model`'s
    own test cannot leak a registered model into every other test in this file."""
    importlib.reload(api)
    yield
    importlib.reload(api)


def test_list_models_returns_the_builtin_adapters() -> None:
    names = {(entry.family, entry.name) for entry in api.list_models()}
    assert names == {
        ("atmosphere", "constant"),
        ("atmosphere", "isa"),
        ("wind", "zero"),
        ("wind", "uniform"),
        ("wind", "profile"),
        ("thrust", "constant"),
        ("gravity_magnitude", "constant"),
        ("gravity_magnitude", "inverse-square"),
        ("gravity_direction", "flat-earth"),
        ("aerodynamics", "linearized"),
        ("aerodynamics", "tabulated"),
        ("airbrake_drag", "constant"),
        ("airbrake_drag", "linearized"),
        ("airbrake_drag", "increment-table"),
        ("airbrake_drag", "table"),
    }


def test_list_models_can_be_scoped_to_one_family() -> None:
    names = {entry.name for entry in api.list_models("gravity_magnitude")}
    assert names == {"constant", "inverse-square"}


def test_list_simulations_returns_flight() -> None:
    assert {entry.name for entry in api.list_simulations()} == {"flight"}


def test_list_optimizations_is_empty_for_now() -> None:
    assert api.list_optimizations() == []


def test_validate_accepts_the_demo_rocket_fixture() -> None:
    scenario = api.validate(_load_demo_rocket())
    assert scenario.seed == 42


def test_validate_raises_config_error_on_bad_input() -> None:
    data = _load_demo_rocket()
    data["dynamics"] = "not-a-real-layout"
    with pytest.raises(ConfigError):
        api.validate(data)


def test_validate_is_idempotent_on_an_already_validated_scenario() -> None:
    scenario = api.validate(_load_demo_rocket())
    assert api.validate(scenario) is scenario


def test_run_simulation_on_the_demo_rocket_fixture_returns_a_populated_result() -> None:
    result = api.run_simulation("flight", _load_demo_rocket())
    assert isinstance(result, SimulationResult)
    assert result.metrics["apogee"] >= 0.0
    assert result.provenance.seed == 42
    # Fully wired, not just "doesn't raise": JSON-safe end to end (§5.2).
    json.loads(json.dumps(result.to_dict()))


def test_run_simulation_accepts_an_already_validated_scenario() -> None:
    scenario = api.validate(_load_demo_rocket())
    result = api.run_simulation("flight", scenario)
    assert isinstance(result, SimulationResult)


def test_run_simulation_on_an_unknown_name_raises_config_error() -> None:
    with pytest.raises(ConfigError):
        api.run_simulation("not-a-real-simulation", _load_demo_rocket())


def test_register_model_adds_a_new_entry_to_the_catalogue() -> None:
    class _DummyAeroConfig(pydantic.BaseModel):
        cd: float = 0.5

    api.register_model(
        "aerodynamics",
        "dummy",
        lambda config: config,
        config_model=_DummyAeroConfig,
        title="Dummy aero",
        docs_label="model:aerodynamics",
    )
    names = {(entry.family, entry.name) for entry in api.list_models("aerodynamics")}
    assert ("aerodynamics", "dummy") in names
    # The builtin aerodynamics adapters (RP-016) are also present -- `register_model` adds to
    # the real registry, it does not replace it.
    assert ("aerodynamics", "linearized") in names
    assert ("aerodynamics", "tabulated") in names


def test_register_model_defaults_title_to_the_name_when_not_given() -> None:
    class _DummyConfig(pydantic.BaseModel):
        pass

    api.register_model("sensors", "dummy", lambda config: config, config_model=_DummyConfig)
    entry = next(e for e in api.list_models("sensors") if e.name == "dummy")
    assert entry.title == "dummy"
