"""`family -> {name -> ModelInfo}` (§6.2), the mechanism `api.list_models()` (RP-008, Seam 1)
will wrap directly.

Populated by **explicit imports only — no filesystem scanning**, and importing this module has
**no module-level side effects** (§6.2): merely `import`ing `rocket_physics.models.registry`
leaves every registry empty. `register_builtin_adapters` is the explicit opt-in a caller invokes
to populate one with this package's own trivial test adapters.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import pydantic

from rocket_physics.errors import ConfigError


@dataclass(frozen=True)
class ModelInfo:
    """One registry entry: `name`/`title`/`docs_label` for the catalogue (§6.2), the pydantic
    `config_model` a caller validates input against, and the `factory` that turns a validated
    config instance into a working adapter."""

    family: str
    name: str
    title: str
    docs_label: str
    config_model: type[pydantic.BaseModel]
    factory: Callable[[Any], Any]


class ModelRegistry:
    """Stateless apart from its own entries (I4-adjacent: a registry is bookkeeping, not a
    model) — `register`/`get`/`list`, nothing else."""

    def __init__(self) -> None:
        self._entries: dict[str, dict[str, ModelInfo]] = {}

    def register(self, entry: ModelInfo) -> None:
        family_entries = self._entries.setdefault(entry.family, {})
        if entry.name in family_entries:
            raise ConfigError(f"a model is already registered as {entry.family}.{entry.name!r}")
        family_entries[entry.name] = entry

    def get(self, family: str, name: str) -> ModelInfo:
        try:
            return self._entries[family][name]
        except KeyError as exc:
            raise ConfigError(f"no model registered for {family}.{name!r}") from exc

    def list(self, family: str | None = None) -> list[ModelInfo]:
        if family is None:
            return [entry for entries in self._entries.values() for entry in entries.values()]
        return list(self._entries.get(family, {}).values())


def register_builtin_adapters(registry: ModelRegistry) -> None:
    """Explicitly imports and registers this package's built-in adapters (RP-006,
    extended by §17/D2 which splits "constant gravity" into separate magnitude/direction
    families, and by RP-016/§22 D3 which adds the two real `AeroModel` adapters -- `barrowman` is
    a pure helper, not an adapter, and is deliberately not registered here): no filesystem
    scanning, and nothing here runs unless a caller invokes this function — merely importing
    `rocket_physics.models.registry` does not populate anything (§6.2)."""
    from rocket_physics.models.aerodynamics.airbrake import (
        ConstantAirbrake,
        ConstantAirbrakeConfig,
        IncrementTableAirbrake,
        IncrementTableAirbrakeConfig,
        LinearizedAirbrake,
        LinearizedAirbrakeConfig,
        TableAirbrake,
        TableAirbrakeConfig,
    )
    from rocket_physics.models.aerodynamics.linearized import LinearizedAero, LinearizedAeroConfig
    from rocket_physics.models.aerodynamics.tabulated import TabulatedAero, TabulatedAeroConfig
    from rocket_physics.models.atmosphere.constant import (
        ConstantAtmosphere,
        ConstantAtmosphereConfig,
    )
    from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
    from rocket_physics.models.gravity.constant import (
        ConstantGravityMagnitude,
        ConstantGravityMagnitudeConfig,
    )
    from rocket_physics.models.gravity.flat_earth_direction import (
        FlatEarthDirection,
        FlatEarthDirectionConfig,
    )
    from rocket_physics.models.gravity.inverse_square import (
        InverseSquareGravityMagnitude,
        InverseSquareGravityMagnitudeConfig,
    )
    from rocket_physics.models.thrust.constant import ConstantThrust, ConstantThrustConfig
    from rocket_physics.models.wind.profile import ProfileWind, ProfileWindConfig
    from rocket_physics.models.wind.uniform import UniformWind, UniformWindConfig
    from rocket_physics.models.wind.zero import ZeroWind, ZeroWindConfig

    registry.register(
        ModelInfo(
            family="atmosphere",
            name="constant",
            title="Constant density",
            docs_label="model:atmosphere",
            config_model=ConstantAtmosphereConfig,
            factory=ConstantAtmosphere,
        )
    )
    registry.register(
        ModelInfo(
            family="atmosphere",
            name="isa",
            title="Standard atmosphere (ISA)",
            docs_label="model:atmosphere",
            config_model=IsaConfig,
            factory=Isa,
        )
    )
    registry.register(
        ModelInfo(
            family="wind",
            name="zero",
            title="No wind",
            docs_label="model:wind",
            config_model=ZeroWindConfig,
            factory=ZeroWind,
        )
    )
    registry.register(
        ModelInfo(
            family="wind",
            name="uniform",
            title="Constant wind",
            docs_label="model:wind",
            config_model=UniformWindConfig,
            factory=UniformWind,
        )
    )
    registry.register(
        ModelInfo(
            family="wind",
            name="profile",
            title="Wind from a table of heights",
            docs_label="model:wind",
            config_model=ProfileWindConfig,
            factory=ProfileWind,
        )
    )
    registry.register(
        ModelInfo(
            family="thrust",
            name="constant",
            title="Constant thrust",
            docs_label="model:thrust",
            config_model=ConstantThrustConfig,
            factory=ConstantThrust,
        )
    )
    registry.register(
        ModelInfo(
            family="gravity_magnitude",
            name="constant",
            title="Constant gravity magnitude",
            docs_label="model:gravity",
            config_model=ConstantGravityMagnitudeConfig,
            factory=ConstantGravityMagnitude,
        )
    )
    registry.register(
        ModelInfo(
            family="gravity_magnitude",
            name="inverse-square",
            title="Gravity weakening with height (flat Earth)",
            docs_label="model:gravity",
            config_model=InverseSquareGravityMagnitudeConfig,
            factory=InverseSquareGravityMagnitude,
        )
    )
    registry.register(
        ModelInfo(
            family="gravity_direction",
            name="flat-earth",
            title="Flat-Earth gravity direction",
            docs_label="model:gravity:direction",
            config_model=FlatEarthDirectionConfig,
            factory=FlatEarthDirection,
        )
    )
    registry.register(
        ModelInfo(
            family="aerodynamics",
            name="linearized",
            title="Linearized aerodynamic coefficients",
            docs_label="model:aerodynamics:linearized",
            config_model=LinearizedAeroConfig,
            factory=LinearizedAero,
        )
    )
    registry.register(
        ModelInfo(
            family="aerodynamics",
            name="tabulated",
            title="Tabulated aerodynamic coefficients",
            docs_label="model:aerodynamics:cfd",
            config_model=TabulatedAeroConfig,
            factory=TabulatedAero,
        )
    )
    registry.register(
        ModelInfo(
            family="airbrake_drag",
            name="constant",
            title="Air brake: constant added drag, scaled by extension",
            docs_label="model:aerodynamics",
            config_model=ConstantAirbrakeConfig,
            factory=ConstantAirbrake,
        )
    )
    registry.register(
        ModelInfo(
            family="airbrake_drag",
            name="linearized",
            title="Air brake: drag linear in extension, slope from a table",
            docs_label="model:aerodynamics",
            config_model=LinearizedAirbrakeConfig,
            factory=LinearizedAirbrake.from_config,
        )
    )
    registry.register(
        ModelInfo(
            family="airbrake_drag",
            name="increment-table",
            title="Air brake: added drag from a table of Mach and extension",
            docs_label="model:aerodynamics",
            config_model=IncrementTableAirbrakeConfig,
            factory=IncrementTableAirbrake,
        )
    )
    registry.register(
        ModelInfo(
            family="airbrake_drag",
            name="table",
            title="Air brake: whole drag coefficient from a table",
            docs_label="model:aerodynamics",
            config_model=TableAirbrakeConfig,
            factory=TableAirbrake,
        )
    )
