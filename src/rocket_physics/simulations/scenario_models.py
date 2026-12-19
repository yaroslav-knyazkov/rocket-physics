"""`simulations/scenario_models.py` -- L3: the model callables a validated `Scenario` resolves to.

- Thrust is read from `Motor.thrust_curve` (linear interpolation over the samples); a `named`
  curve is meant to be resolved by `loaders/` before the config is built.
- Mass flow comes from `LinearBurnMass`, built from `Motor`.
- Gravity is resolved as two lookups, magnitude and direction, and composed.
- Wind is the selected wind model, seen by the flight as the velocity of the air.
- Drag is `drag_force` fed by the resolved atmosphere and aerodynamics models, at zero angle of
  attack (the point mass flies into the relative wind).
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import numpy as np
import pydantic

from rocket_physics.config.motor import ThrustCurveSpec
from rocket_physics.config.scenario import Scenario
from rocket_physics.config.selection import ModelSelection
from rocket_physics.dynamics.forces import drag_force
from rocket_physics.dynamics.surroundings import AirVelocity
from rocket_physics.dynamics.translational import DragFn, ModelOutput
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.models.gravity.composite import CompositeGravity
from rocket_physics.models.mass.linear_burn import LinearBurnMass, LinearBurnMassConfig
from rocket_physics.models.protocols import (
    AeroModel,
    AtmosphereModel,
    ControlState,
    FlowState,
    WindModel,
)
from rocket_physics.models.registry import ModelRegistry

# For an aero model that cannot say whether it depends on Mach: Mach 0 (the value used when there
# is no speed of sound), a fine grid up to 6, and a few high values.
_PROBE_MACH_NUMBERS = np.concatenate([np.linspace(0.0, 6.0, 1201), [10.0, 20.0]])


@dataclass(frozen=True)
class ScenarioModels:
    gravity: CompositeGravity
    thrust: Callable[[float | np.ndarray], np.ndarray]
    body: BodyAero
    drag: DragFn
    mass_flow_rate: Callable[[Any], ModelOutput]
    air_velocity: AirVelocity
    air_density: Callable[[np.ndarray], np.ndarray]
    selection: dict[str, str]


def resolve_scenario_models(scenario: Scenario, registry: ModelRegistry) -> ScenarioModels:
    """One registry lookup per family (gravity as magnitude plus direction)."""
    environment = scenario.environment
    built = [
        _build(registry, family, selection, where)
        for family, where, selection in _selections(scenario)
    ]
    magnitude, direction, atmosphere, aero, wind = built
    _require_speed_of_sound_if_aero_needs_mach(atmosphere, aero, scenario.site.elevation)
    body = BodyAero(atmosphere, aero, reference_area=scenario.rocket.reference_area)
    return ScenarioModels(
        gravity=CompositeGravity(magnitude, direction),
        thrust=thrust_from_curve(scenario.motor.thrust_curve),
        body=body,
        drag=body.drag,
        mass_flow_rate=LinearBurnMass(
            LinearBurnMassConfig(
                propellant_mass_kg=scenario.motor.propellant_mass,
                burn_time_s=scenario.motor.burn_time,
            )
        ).flow_rate,
        air_velocity=air_velocity_from_wind(wind),
        air_density=lambda altitude: np.asarray(atmosphere.state(np.asarray(altitude)).density),
        selection={
            "gravity_magnitude": environment.gravity.magnitude.name,
            "gravity_direction": environment.gravity.direction.name,
            "atmosphere": environment.atmosphere.name,
            "wind": environment.wind.name,
            "aerodynamics": scenario.rocket.aero.name,
        },
    )


def _model_config(
    registry: ModelRegistry, family: str, selection: ModelSelection, where: str
) -> Any:
    entry = registry.get(family, selection.name)
    try:
        return entry.config_model(**selection.params)
    except pydantic.ValidationError as exc:
        raise ConfigError(
            f"{where} = {selection.name!r}: the parameters are not valid for this model\n{exc}"
        ) from exc


def _build(registry: ModelRegistry, family: str, selection: ModelSelection, where: str) -> Any:
    return registry.get(family, selection.name).factory(
        _model_config(registry, family, selection, where)
    )


def check_model_parameters(scenario: Scenario, registry: ModelRegistry) -> None:
    """Raise `ConfigError` if the parameters of any selected model do not fit that model, so
    `api.validate` finds them before a run."""
    for family, where, selection in _selections(scenario):
        _model_config(registry, family, selection, where)


def _selections(scenario: Scenario) -> list[tuple[str, str, ModelSelection]]:
    environment = scenario.environment
    return [
        ("gravity_magnitude", "environment.gravity.magnitude", environment.gravity.magnitude),
        ("gravity_direction", "environment.gravity.direction", environment.gravity.direction),
        ("atmosphere", "environment.atmosphere", environment.atmosphere),
        ("aerodynamics", "rocket.aero", scenario.rocket.aero),
        ("wind", "environment.wind", environment.wind),
    ]


def air_velocity_from_wind(wind: WindModel) -> AirVelocity:
    """The wind is a function of the height above the pad (`-Down`, the pad is the origin).
    The model is asked once here, so a wind that does not return a North, East, Down vector per
    height is refused before the run."""
    heights = np.array([0.0, 1.0])
    try:
        shape = np.shape(wind.velocity(heights, np.asarray(0.0)))
    except Exception as exc:  # a custom model may raise anything
        raise ModelError(
            f"could not evaluate the wind model ({type(exc).__name__}: {exc})"
        ) from exc
    if shape != (2, 3):
        raise ModelError(
            f"the wind model must return one (North, East, Down) vector per height: expected "
            f"shape (2, 3) for 2 heights, got {shape}"
        )
    return lambda t, pos: wind.velocity(-pos[..., 2], np.asarray(t))


def thrust_from_curve(
    thrust_curve: ThrustCurveSpec,
) -> Callable[[float | np.ndarray], np.ndarray]:
    if thrust_curve.kind != "samples":
        raise ModelError(
            "motor.thrust_curve.kind must be 'samples' here -- 'named' curves are meant to be "
            "resolved by loaders/ before the config is built (config/motor.py)"
        )
    t_samples = np.asarray(thrust_curve.t, dtype=float)
    f_samples = np.asarray(thrust_curve.F, dtype=float)
    return lambda t: np.asarray(np.interp(t, t_samples, f_samples))


@dataclass(frozen=True)
class BodyFlow:
    """What the air does to the body at an altitude and a speed through the air. `mach` is NaN
    where the atmosphere gives no speed of sound."""

    mach: np.ndarray
    dynamic_pressure: np.ndarray
    drag_coefficient: np.ndarray
    drag: np.ndarray


class BodyAero:
    """The drag of the bare body from the resolved atmosphere and aerodynamics models, at zero
    angle of attack. The flight uses `drag`; `flow` gives the details behind it for the history of
    a finished run, so there is one drag formula."""

    def __init__(
        self, atmosphere: AtmosphereModel, aero: AeroModel, *, reference_area: float
    ) -> None:
        self._atmosphere = atmosphere
        self._aero = aero
        self._reference_area = reference_area

    def flow(self, altitude: np.ndarray, speed: np.ndarray) -> BodyFlow:
        """Density and speed of sound are read at the altitude. Mach is taken as 0 for the drag
        when the atmosphere gives no speed of sound, which is safe only because
        `_require_speed_of_sound_if_aero_needs_mach` has shown before the run that the drag does
        not change with Mach."""
        speed = np.asarray(speed, dtype=float)
        state = self._atmosphere.state(np.asarray(altitude, dtype=float))
        has_sound = state.speed_of_sound is not None
        mach = speed / state.speed_of_sound if has_sound else 0.0 * speed
        coefficients = self._aero.coefficients(
            FlowState(mach=mach, angle_of_attack=np.zeros_like(speed)), ControlState(values={})
        )
        return BodyFlow(
            mach=mach if has_sound else np.full_like(speed, np.nan),
            dynamic_pressure=0.5 * np.asarray(state.density) * speed**2,
            drag_coefficient=np.asarray(coefficients.drag),
            drag=drag_force(
                density=state.density,
                speed=speed,
                reference_area=self._reference_area,
                drag_coefficient=coefficients.drag,
            ),
        )

    def drag(self, t: float, altitude: np.ndarray, speed: np.ndarray) -> ModelOutput:
        """`DragFn`: no aero model here is time-dependent."""
        del t
        return self.flow(altitude, speed).drag


def drag_from_models(
    atmosphere: AtmosphereModel,
    aero: AeroModel,
    *,
    reference_area: float,
) -> DragFn:
    return BodyAero(atmosphere, aero, reference_area=reference_area).drag


def _require_speed_of_sound_if_aero_needs_mach(
    atmosphere: AtmosphereModel, aero: AeroModel, altitude: float
) -> None:
    """Fail before the run, not with a wrong drag halfway through it: an aero model whose drag
    depends on Mach needs an atmosphere that supplies a speed of sound. A model that knows its own
    answer (`drag_depends_on_mach`, as a table does) is believed; any other is probed with the
    drag at zero angle of attack on a fine grid of Mach numbers from 0. A flat drag needs no
    Mach."""
    if atmosphere.state(np.array([altitude])).speed_of_sound is not None:
        return
    needs_mach = getattr(aero, "drag_depends_on_mach", None)
    if needs_mach is None:
        needs_mach = _drag_varies_over_probe_grid(aero)
    if needs_mach:
        raise ModelError(
            "the selected aerodynamics model depends on Mach number, but the selected "
            "atmosphere gives no speed of sound; choose an atmosphere that does (e.g. 'isa')."
        )


def _drag_varies_over_probe_grid(aero: AeroModel) -> bool:
    count = len(_PROBE_MACH_NUMBERS)
    probe = FlowState(mach=_PROBE_MACH_NUMBERS, angle_of_attack=np.zeros(count))
    try:
        drag = np.asarray(aero.coefficients(probe, ControlState(values={})).drag, dtype=float)
    except Exception as exc:  # a custom model may raise anything
        raise ModelError(
            f"could not evaluate the aerodynamics model to check whether it needs Mach number "
            f"({type(exc).__name__}: {exc})"
        ) from exc
    if drag.shape != (count,) or not np.all(np.isfinite(drag)):
        raise ModelError(
            "the aerodynamics model's drag is not finite (or not one value per Mach number) "
            "at the Mach numbers 0 to 20 used to check whether it needs Mach number"
        )
    return not np.allclose(drag, drag[0], rtol=1e-12, atol=0.0)
