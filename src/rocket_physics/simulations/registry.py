"""`simulations/registry.py` -- L3 "SIMULATIONS" taxonomy (§7): `name -> SimulationInfo`, the
catalogue `api.list_simulations()` wraps directly and `api.run_simulation(name, ...)` dispatches
through. Mirrors `models/registry.py`'s `ModelInfo`/`ModelRegistry` shape (RP-006) one level up,
without the per-family grouping (a simulation name is already unique): explicit registration
only, no filesystem scanning, and merely importing this module has no side effects (§6.2).
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from rocket_physics.config.scenario import Scenario
from rocket_physics.errors import ConfigError
from rocket_physics.models.registry import ModelRegistry
from rocket_physics.progress import ProgressSink
from rocket_physics.types.results import SimulationResult


@dataclass(frozen=True)
class SimulationInfo:
    """One registry entry: `name`/`title` for the catalogue (§6.2), and the `run` callable
    `api.run_simulation` dispatches to -- a validated `Scenario`, the model registry to resolve
    selections against, and an optional progress sink in, a `SimulationResult` out."""

    name: str
    title: str
    run: Callable[[Scenario, ModelRegistry, ProgressSink | None], SimulationResult]


class SimulationRegistry:
    """Stateless apart from its own entries -- bookkeeping, not a simulation (I4-adjacent, the
    same rationale `models.registry.ModelRegistry` uses)."""

    def __init__(self) -> None:
        self._entries: dict[str, SimulationInfo] = {}

    def register(self, entry: SimulationInfo) -> None:
        if entry.name in self._entries:
            raise ConfigError(f"a simulation is already registered as {entry.name!r}")
        self._entries[entry.name] = entry

    def get(self, name: str) -> SimulationInfo:
        try:
            return self._entries[name]
        except KeyError as exc:
            raise ConfigError(f"no simulation registered as {name!r}") from exc

    def list(self) -> list[SimulationInfo]:
        return list(self._entries.values())


def register_builtin_simulations(registry: SimulationRegistry) -> None:
    """The single entry: `"flight"` -> `simulations.flight.run_flight_from_scenario`.
    M2/M3's `ensemble`/`sweep` land here once RP-011/RP-012 are unblocked (deferred, §5.4)."""
    from rocket_physics.simulations.flight import run_flight_from_scenario

    registry.register(
        SimulationInfo(name="flight", title="Single nominal flight", run=run_flight_from_scenario)
    )
