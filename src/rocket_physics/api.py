"""`rocket_physics.api` -- **SEAM 1** (§6.2): the only module a non-core caller may import.

Catalogue (`list_models`, `list_simulations`, `list_optimizations`), execution (`validate`,
`run_simulation`), extension (`register_model`) -- per §6.2's surface sketch, with two
deliberate departures from it, both flagged in the RP-008 report:

- **Both registries are built lazily**, on first use, rather than at module import time.
  `register_builtin_adapters`/`register_builtin_simulations` only ever do explicit, hardcoded
  imports (never filesystem scanning), so calling them eagerly at import time would arguably
  already be consistent with §6.2's "no module-level side effects... build registries by
  scanning the filesystem" wording -- but lazy init is the stricter, unambiguous reading, chosen
  so `import rocket_physics.api` provably does no work at all, not an interpretation of "no
  scanning" that happens to also hold.
- **`register_model` takes a required `config_model` keyword** beyond §6.2's illustrative sketch
  (`register_model(family, name, factory, *, docs_label=None)`, no `config_model`):
  `models.registry.ModelInfo` (RP-006) requires a `config_model` on every entry, and nothing
  elides that requirement for an externally-registered model either.

`list_optimizations` returns `[]`: no `optimizations/` ticket has landed in this stage (§9's
execution order ends at RP-008; M1 is the only dynamics model in scope).
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from typing import Any

import pydantic

from rocket_physics.actuators.interface import Actuator
from rocket_physics.config.scenario import Scenario
from rocket_physics.models.registry import ModelInfo, ModelRegistry, register_builtin_adapters
from rocket_physics.progress import ProgressSink
from rocket_physics.simulations.avionics.loop import Consumer
from rocket_physics.simulations.flight import run_flight_from_scenario as _run_flight_from_scenario
from rocket_physics.simulations.flight_history import FlightHistory
from rocket_physics.simulations.flight_history import flight_history as _flight_history
from rocket_physics.simulations.monte_carlo import run_monte_carlo as _run_monte_carlo
from rocket_physics.simulations.monte_carlo import sample_scenario as _sample_scenario
from rocket_physics.simulations.registry import (
    SimulationInfo,
    SimulationRegistry,
    register_builtin_simulations,
)
from rocket_physics.simulations.scenario_control import Controller
from rocket_physics.simulations.scenario_models import check_model_parameters
from rocket_physics.types.monte_carlo import MonteCarloResult
from rocket_physics.types.results import SimulationResult

_model_registry: ModelRegistry | None = None
_simulation_registry: SimulationRegistry | None = None


def _get_model_registry() -> ModelRegistry:
    global _model_registry
    if _model_registry is None:
        _model_registry = ModelRegistry()
        register_builtin_adapters(_model_registry)
    return _model_registry


def _get_simulation_registry() -> SimulationRegistry:
    global _simulation_registry
    if _simulation_registry is None:
        _simulation_registry = SimulationRegistry()
        register_builtin_simulations(_simulation_registry)
    return _simulation_registry


def list_models(family: str | None = None) -> list[ModelInfo]:
    """Every registered model adapter, optionally scoped to one `family` (§6.2)."""
    return _get_model_registry().list(family)


def list_simulations() -> list[SimulationInfo]:
    """Every registered simulation kind (§6.2) -- just `"flight"` while M1 is the only dynamics
    model in scope (RP-008); `ensemble`/`sweep` land with M2/M3 (deferred, §5.4)."""
    return _get_simulation_registry().list()


def list_optimizations() -> list[Any]:
    """`[]` for now -- see this module's own docstring."""
    return []


def validate(config: Mapping[str, Any] | Scenario) -> Scenario:
    """Validate `config` into a `Scenario`, raising `ConfigError` on failure (§6.2). The parameters
    of every selected model are checked against that model too. Passing an already-validated
    `Scenario` checks the model parameters and returns it unchanged."""
    if isinstance(config, Scenario):
        scenario = config
    else:
        scenario = Scenario.validate(config)  # type: ignore[assignment]  # see config/_base.py
    check_model_parameters(scenario, _get_model_registry())
    return scenario


def run_simulation(
    name: str,
    config: Mapping[str, Any] | Scenario,
    *,
    progress: ProgressSink | None = None,
) -> SimulationResult:
    """Validate `config` and run the named simulation (§6.2). `name="flight"` is the only kind
    RP-008 wires up (M2's `ensemble`/M3's `sweep` are deferred, §5.4)."""
    scenario = validate(config)
    entry = _get_simulation_registry().get(name)
    return entry.run(scenario, _get_model_registry(), progress)


def run_flight_from_scenario(
    config: Mapping[str, Any] | Scenario,
    *,
    progress: ProgressSink | None = None,
    n_members: int = 1,
    flight_duration_s: float | None = None,
    controller: Controller | None = None,
    actuator: Actuator | None = None,
    consumer: Consumer | None = None,
) -> SimulationResult:
    """`run_simulation("flight", config)` with the hooks of a loop around the flight: `controller`
    (any `estimate -> command` callable, for `[control]`), `actuator` (any `Actuator`, a force
    and no moment) and, for `[avionics]`, `consumer` (`NavEstimate -> command | None`).
    `flight_duration_s` replaces `integration.duration`."""
    return _run_flight_from_scenario(
        validate(config),
        _get_model_registry(),
        progress,
        n_members=n_members,
        flight_duration_s=flight_duration_s,
        controller=controller,
        actuator=actuator,
        consumer=consumer,
    )


def flight_history(config: Mapping[str, Any] | Scenario, result: SimulationResult) -> FlightHistory:
    """Mach, dynamic pressure, drag, thrust, mass and acceleration along a finished flight of
    `config`, from the models the flight used."""
    return _flight_history(validate(config), _get_model_registry(), result)


def run_monte_carlo(
    config: Mapping[str, Any] | Scenario,
    *,
    samples: int,
    workers: int = 1,
    progress: ProgressSink | None = None,
) -> MonteCarloResult:
    """Fly `samples` variants of `config`, each with the fields of its `dispersion` drawn anew,
    in `workers` processes (on Windows, call it under `if __name__ == "__main__":`). Samples
    that fail are listed in the result, not raised. Models added with `register_model` need
    `workers=1`. The result is reproducible for the scenario `seed`."""
    return _run_monte_carlo(
        validate(config), _get_model_registry(), samples=samples, workers=workers, progress=progress
    )


def monte_carlo_sample(config: Mapping[str, Any] | Scenario, index: int) -> Scenario:
    """The scenario of sample `index` of a study of `config`, to fly in full with
    `run_simulation("flight", ...)`."""
    return validate(_sample_scenario(validate(config), index))


def register_model(
    family: str,
    name: str,
    factory: Callable[[Any], Any],
    *,
    config_model: type[pydantic.BaseModel],
    title: str | None = None,
    docs_label: str | None = None,
) -> None:
    """Plug in a model without code in `src/` (§6.2) -- the extension point a consumer uses for
    a family this package has no adapter for yet (e.g. a real aerodynamics model). `title`
    defaults to `name`; `docs_label` defaults to `""` -- an externally-registered model may have
    no `dev/docs/latex/` counterpart in this repo at all (§8 only covers `src/`'s own
    models)."""
    _get_model_registry().register(
        ModelInfo(
            family=family,
            name=name,
            title=title if title is not None else name,
            docs_label=docs_label if docs_label is not None else "",
            config_model=config_model,
            factory=factory,
        )
    )
