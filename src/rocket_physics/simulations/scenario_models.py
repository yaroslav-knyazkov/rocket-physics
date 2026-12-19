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

from rocket_physics.config.motor import ThrustCurveSpec
from rocket_physics.config.scenario import Scenario
from rocket_physics.config.selection import ModelSelection
from rocket_physics.dynamics.forces import drag_force
from rocket_physics.dynamics.surroundings import AirVelocity
from rocket_physics.dynamics.translational import DragFn, ModelOutput
from rocket_physics.errors import ModelError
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

_PROBE_MACH_NUMBERS = (0.3, 0.9, 1.1, 2.0)


@dataclass(frozen=True)
class ScenarioModels:
    gravity: CompositeGravity
    thrust: Callable[[float], np.ndarray]
    drag: DragFn
    mass_flow_rate: Callable[[Any], ModelOutput]
    air_velocity: AirVelocity
    selection: dict[str, str]


def resolve_scenario_models(scenario: Scenario, registry: ModelRegistry) -> ScenarioModels:
    """One registry lookup per family (gravity as magnitude plus direction)."""
    environment = scenario.environment
    magnitude = _build(registry, "gravity_magnitude", environment.gravity.magnitude)
    direction = _build(registry, "gravity_direction", environment.gravity.direction)
    atmosphere = _build(registry, "atmosphere", environment.atmosphere)
    aero = _build(registry, "aerodynamics", scenario.rocket.aero)
    wind = _build(registry, "wind", environment.wind)
    _require_speed_of_sound_if_aero_needs_mach(atmosphere, aero, scenario.site.elevation)
    return ScenarioModels(
        gravity=CompositeGravity(magnitude, direction),
        thrust=thrust_from_curve(scenario.motor.thrust_curve),
        drag=drag_from_models(atmosphere, aero, reference_area=scenario.rocket.reference_area),
        mass_flow_rate=LinearBurnMass(
            LinearBurnMassConfig(
                propellant_mass_kg=scenario.motor.propellant_mass,
                burn_time_s=scenario.motor.burn_time,
            )
        ).flow_rate,
        air_velocity=air_velocity_from_wind(wind),
        selection={
            "gravity_magnitude": environment.gravity.magnitude.name,
            "gravity_direction": environment.gravity.direction.name,
            "atmosphere": environment.atmosphere.name,
            "wind": environment.wind.name,
            "aerodynamics": scenario.rocket.aero.name,
        },
    )


def _build(registry: ModelRegistry, family: str, selection: ModelSelection) -> Any:
    entry = registry.get(family, selection.name)
    return entry.factory(entry.config_model(**selection.params))


def air_velocity_from_wind(wind: WindModel) -> AirVelocity:
    """The wind is a function of the height above the pad (`-Down`, the pad is the origin)."""
    return lambda t, pos: wind.velocity(-pos[..., 2], np.asarray(t))


def thrust_from_curve(thrust_curve: ThrustCurveSpec) -> Callable[[float], np.ndarray]:
    if thrust_curve.kind != "samples":
        raise ModelError(
            "motor.thrust_curve.kind must be 'samples' here -- 'named' curves are meant to be "
            "resolved by loaders/ before the config is built (config/motor.py)"
        )
    t_samples = np.asarray(thrust_curve.t, dtype=float)
    f_samples = np.asarray(thrust_curve.F, dtype=float)
    return lambda t: np.asarray(np.interp(t, t_samples, f_samples))


def drag_from_models(
    atmosphere: AtmosphereModel,
    aero: AeroModel,
    *,
    reference_area: float,
) -> DragFn:
    """`drag(t, altitude, speed)`: density and speed of sound are read at the current altitude.
    Mach is taken as 0 when the atmosphere gives no speed of sound, which is safe only because
    `_require_speed_of_sound_if_aero_needs_mach` has shown before the run that the drag does not
    change with Mach."""

    def drag(t: float, altitude: np.ndarray, speed: np.ndarray) -> ModelOutput:
        del t  # no aero model here is time-dependent
        speed = np.asarray(speed, dtype=float)
        state = atmosphere.state(np.asarray(altitude, dtype=float))
        mach = speed / state.speed_of_sound if state.speed_of_sound is not None else 0.0 * speed
        coefficients = aero.coefficients(
            FlowState(mach=mach, angle_of_attack=np.zeros_like(speed)), ControlState(values={})
        )
        return drag_force(
            density=state.density,
            speed=speed,
            reference_area=reference_area,
            drag_coefficient=coefficients.drag,
        )

    return drag


def _require_speed_of_sound_if_aero_needs_mach(
    atmosphere: AtmosphereModel, aero: AeroModel, altitude: float
) -> None:
    """Fail before the run, not with a wrong drag halfway through it: an aero model whose drag
    depends on Mach needs an atmosphere that supplies a speed of sound. Probed by asking for the
    drag at zero angle of attack at a few finite Mach numbers; a flat table does not need Mach."""
    if atmosphere.state(np.array([altitude])).speed_of_sound is not None:
        return
    probe = FlowState(mach=np.array(_PROBE_MACH_NUMBERS), angle_of_attack=np.zeros(4))
    try:
        drag = np.asarray(aero.coefficients(probe, ControlState(values={})).drag, dtype=float)
    except Exception as exc:  # a custom model may raise anything
        raise ModelError(
            f"could not evaluate the aerodynamics model to check whether it needs Mach number "
            f"({type(exc).__name__}: {exc})"
        ) from exc
    if drag.shape != (4,) or not np.all(np.isfinite(drag)):
        raise ModelError(
            "the aerodynamics model's drag is not finite (or not one value per Mach number) "
            f"at Mach numbers {_PROBE_MACH_NUMBERS}"
        )
    if not np.allclose(drag, drag[0], rtol=1e-12, atol=0.0):
        raise ModelError(
            "the selected aerodynamics model depends on Mach number, but the selected "
            "atmosphere gives no speed of sound; choose an atmosphere that does (e.g. 'isa')."
        )
