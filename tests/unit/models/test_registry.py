"""models/registry.py: family -> {name -> ModelInfo}, populated by explicit imports only — no
filesystem scanning, no module-level side effects (§6.2).
"""

import pydantic
import pytest

from rocket_physics.errors import ConfigError
from rocket_physics.models.registry import ModelInfo, ModelRegistry, register_builtin_adapters


class _DummyConfig(pydantic.BaseModel):
    value: float = 1.0


def _make_entry(family: str = "atmosphere", name: str = "dummy") -> ModelInfo:
    return ModelInfo(
        family=family,
        name=name,
        title="Dummy",
        docs_label="model:atmosphere",
        config_model=_DummyConfig,
        factory=lambda config: config,
    )


def test_register_then_get_returns_the_same_entry() -> None:
    registry = ModelRegistry()
    entry = _make_entry()
    registry.register(entry)
    assert registry.get("atmosphere", "dummy") is entry


def test_get_on_an_unknown_family_or_name_raises_config_error() -> None:
    registry = ModelRegistry()
    with pytest.raises(ConfigError):
        registry.get("atmosphere", "nope")
    registry.register(_make_entry())
    with pytest.raises(ConfigError):
        registry.get("nope", "dummy")


def test_registering_the_same_family_and_name_twice_raises() -> None:
    registry = ModelRegistry()
    registry.register(_make_entry())
    with pytest.raises(ConfigError):
        registry.register(_make_entry())


def test_list_with_no_family_returns_every_registered_entry() -> None:
    registry = ModelRegistry()
    registry.register(_make_entry(family="atmosphere", name="a"))
    registry.register(_make_entry(family="wind", name="b"))
    assert {entry.name for entry in registry.list()} == {"a", "b"}


def test_list_scoped_to_one_family_excludes_the_others() -> None:
    registry = ModelRegistry()
    registry.register(_make_entry(family="atmosphere", name="a"))
    registry.register(_make_entry(family="wind", name="b"))
    assert [entry.name for entry in registry.list("atmosphere")] == ["a"]


def test_an_empty_registry_has_no_entries_for_an_unregistered_family() -> None:
    assert ModelRegistry().list("atmosphere") == []


def test_register_builtin_adapters_populates_exactly_the_builtin_set() -> None:
    # `barrowman` is a pure helper, not an adapter, and is deliberately not registered here.
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    by_family_and_name = {(entry.family, entry.name) for entry in registry.list()}
    assert by_family_and_name == {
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


def test_register_builtin_adapters_entries_build_a_working_adapter_from_their_config_model() -> (
    None
):
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    entry = registry.get("gravity_magnitude", "constant")
    config = entry.config_model(magnitude_m_s2=9.8)
    adapter = entry.factory(config)
    assert adapter.magnitude(0.0) == 9.8


def test_importing_the_registry_module_has_no_side_effects() -> None:
    # §6.2: "no module-level side effects" — importing registry.py must never pre-populate it.
    import importlib

    import rocket_physics.models.registry as registry_module

    importlib.reload(registry_module)
    assert registry_module.ModelRegistry().list() == []
