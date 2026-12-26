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

import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import numpy as np
import pydantic

from rocket_physics.config.motor import Motor, ThrustCurveSpec
from rocket_physics.config.rocket import RigidBodySpec
from rocket_physics.config.scenario import Scenario
from rocket_physics.config.selection import ModelSelection
from rocket_physics.constants import STANDARD_GRAVITY_M_S2
from rocket_physics.dynamics.forces import drag_force
from rocket_physics.dynamics.loads import (
    AxialAero,
    OpenRocketAxial,
    RigidBodyModels,
    TableAxialAero,
    ThrustGeometry,
)
from rocket_physics.dynamics.models import Dynamics, Planar, PointMass, SixDof
from rocket_physics.dynamics.rail import rail_plane_normal
from rocket_physics.dynamics.surroundings import AirVelocity
from rocket_physics.dynamics.translational import DragFn, ModelOutput
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.models.aerodynamics.airbrake import AirbrakeDrag
from rocket_physics.models.aerodynamics.lifting import (
    BuildupLiftingAero,
    NormalForceTable,
    TableLiftingAero,
)
from rocket_physics.models.gravity.composite import CompositeGravity
from rocket_physics.models.mass.from_curve import FromCurveMass, FromCurveMassConfig
from rocket_physics.models.mass.linear_burn import LinearBurnMass, LinearBurnMassConfig
from rocket_physics.models.mass.properties import (
    GrainGeometry,
    MassProperties,
    MassPropertiesConfig,
    PrincipalMoments,
)
from rocket_physics.models.protocols import (
    AeroModel,
    AtmosphereModel,
    AtmosphereState,
    ControlState,
    FlowState,
    LiftingAero,
    WindModel,
)
from rocket_physics.models.registry import ModelRegistry
from rocket_physics.models.thrust.curve import ThrustCurve, ThrustCurveConfig
from rocket_physics.models.thrust.pressure_corrected import (
    PressureCorrectedThrust,
    PressureCorrectedThrustConfig,
)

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
    atmosphere: AtmosphereModel
    thrust_at_altitude: Callable[[float, np.ndarray], ModelOutput] | None = None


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
        thrust_at_altitude=_thrust_at_altitude(scenario, atmosphere),
        body=body,
        drag=body.drag,
        mass_flow_rate=_mass_flow_rate(scenario.motor),
        atmosphere=atmosphere,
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


def rigid_body_from_scenario(scenario: Scenario, models: ScenarioModels) -> RigidBodyModels:
    """What planar and 6dof flight need besides the point mass: mass properties, the normal-force
    data, the body-axis axial coefficient (OpenRocket's angle-of-attack multiplier on the drag of
    the resolved aero model, or the user's table: decision D5), damping and the thrust geometry.
    Every physical input is the scenario's; `Scenario` has already insisted on them."""
    rocket, motor = scenario.rocket, scenario.motor
    spec = rocket.rigid_body
    assert spec is not None and rocket.inertia_dry is not None  # checked by `Scenario`
    misalignment = motor.misalignment
    return RigidBodyModels(
        mass=MassProperties(_mass_properties_config(scenario)),
        lifting=_lifting_aero(scenario),
        axial=_axial_aero(spec, models),
        reference_area=rocket.reference_area,
        reference_diameter=rocket.reference_diameter,
        c_lp=0.0 if spec.c_lp is None else spec.c_lp,  # `Scenario` requires it for 6dof only
        c_mq=spec.c_mq,
        thrust_geometry=ThrustGeometry(
            nozzle_station=rocket.length if motor.nozzle_station is None else motor.nozzle_station,
            offset_y=misalignment.offset_y,
            offset_z=misalignment.offset_z,
            misalignment=math.radians(misalignment.angle_deg),
            azimuth=math.radians(misalignment.azimuth_deg),
        ),
        mass_flow_rate=models.mass_flow_rate,
        c_l0=spec.c_l0,
        jet_damping=spec.jet_damping,
    )


def dynamics_from_scenario(scenario: Scenario, models: ScenarioModels) -> Dynamics:
    """The model of motion the scenario asks for."""
    normal = rail_plane_normal(scenario.site.rail_azimuth)
    if scenario.dynamics == "point":
        return PointMass(rail_normal=normal)  # only the sensors use it (a vertical rail)
    rigid = rigid_body_from_scenario(scenario, models)
    if scenario.dynamics == "planar":
        return Planar(rigid, normal)
    return SixDof(rigid, normal)


def _mass_properties_config(scenario: Scenario) -> MassPropertiesConfig:
    rocket, motor = scenario.rocket, scenario.motor
    assert rocket.inertia_dry is not None
    inertia = rocket.inertia_dry
    propellant = motor.propellant_inertia
    grain = motor.grain
    return MassPropertiesConfig(
        dry_mass_kg=rocket.dry_mass,
        dry_cg_m=rocket.cg_dry,
        dry_inertia=PrincipalMoments(roll=inertia.roll, pitch=inertia.pitch, yaw=inertia.yaw),
        propellant_mass_kg=motor.propellant_mass,
        propellant_station_m=motor.propellant_station,
        # the propellant is axisymmetric: its yaw inertia is its pitch inertia
        propellant_inertia=None
        if propellant is None
        else PrincipalMoments(roll=propellant.roll, pitch=propellant.pitch, yaw=propellant.pitch),
        grain=None
        if grain is None
        else GrainGeometry(
            length_m=grain.length,
            outer_diameter_m=grain.outer_diameter,
            core_diameter_m=grain.core_diameter,
        ),
    )


def _axial_aero(spec: RigidBodySpec, models: ScenarioModels) -> AxialAero:
    """The body-axis `C_A(Ma, alpha)`: OpenRocket's multiplier on the drag of the resolved aero
    model, or the user's table (degrees in the config, radians inside)."""
    if spec.axial == "openrocket":
        return OpenRocketAxial(models.body.drag_coefficient)
    table = spec.axial_table
    assert table is not None  # `RigidBodySpec` insists on it
    return TableAxialAero(
        mach=table.mach, alpha=[math.radians(a) for a in table.alpha_deg], c_a=table.c_a
    )


def _lifting_aero(scenario: Scenario) -> LiftingAero:
    spec = scenario.rocket.rigid_body
    assert spec is not None
    if spec.normal_force == "buildup":
        return BuildupLiftingAero(scenario.rocket.geometry)
    table = spec.normal_force_table
    assert table is not None  # `RigidBodySpec` insists on it
    return TableLiftingAero(
        NormalForceTable(
            mach=tuple(table.mach), c_n_alpha=tuple(table.c_n_alpha), x_cp_m=tuple(table.x_cp)
        )
    )


def _model_config(
    registry: ModelRegistry, family: str, selection: ModelSelection, where: str
) -> Any:
    entry = registry.get(family, selection.name)
    try:
        return entry.config_model(**selection.params)
    except pydantic.ValidationError as exc:
        allowed = ""
        if any(error["type"] == "extra_forbidden" for error in exc.errors()):
            allowed = f"\nallowed parameters: {sorted(entry.config_model.model_fields)}"
        raise ConfigError(
            f"{where} = {selection.name!r}: the parameters are not valid for this model\n{exc}"
            f"{allowed}"
        ) from exc


def _build(registry: ModelRegistry, family: str, selection: ModelSelection, where: str) -> Any:
    return registry.get(family, selection.name).factory(
        _model_config(registry, family, selection, where)
    )


def build_airbrake_drag(
    scenario: Scenario, registry: ModelRegistry, atmosphere: AtmosphereModel
) -> AirbrakeDrag:
    """The drag model of the scenario's `[airbrake]`; refused if it needs a Mach number and the
    atmosphere gives no speed of sound."""
    assert scenario.airbrake is not None
    drag: AirbrakeDrag = _build(registry, "airbrake_drag", scenario.airbrake.drag, "airbrake.drag")
    sound = atmosphere.state(np.array([scenario.site.elevation])).speed_of_sound
    if drag.depends_on_mach and sound is None:
        raise ModelError(
            "the air brake drag depends on Mach number, but the selected atmosphere gives no "
            "speed of sound; choose an atmosphere that does (e.g. 'isa')."
        )
    return drag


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


def _thrust_at_altitude(
    scenario: Scenario, atmosphere: AtmosphereModel
) -> Callable[[float, np.ndarray], ModelOutput] | None:
    """The curve plus `A_e (p_ref - p_a)` while the motor burns, if the motor has a
    `reference_pressure`; None if not."""
    motor = scenario.motor
    if motor.reference_pressure is None:
        return None
    if atmosphere.state(np.array([scenario.site.elevation])).ambient_pressure is None:
        raise ConfigError(
            "motor.reference_pressure needs an atmosphere that gives the pressure (e.g. 'isa')"
        )
    thrust_from_curve(motor.thrust_curve)  # refuses a curve that is not given as samples
    curve = ThrustCurve(
        ThrustCurveConfig(time_s=motor.thrust_curve.t or [], thrust_n=motor.thrust_curve.F or [])
    )
    model = PressureCorrectedThrust(
        curve,
        PressureCorrectedThrustConfig(
            reference_pressure_pa=motor.reference_pressure,
            nozzle_exit_area_m2=motor.nozzle_exit_area,
            burn_time_s=motor.burn_time,
        ),
    )

    def thrust(t: float, altitude: np.ndarray) -> np.ndarray:
        pressure = atmosphere.state(altitude).ambient_pressure
        assert pressure is not None
        return model.thrust(np.asarray(t), pressure)

    return thrust


def _mass_flow_rate(motor: Motor) -> Callable[[Any], ModelOutput]:
    """Propellant flow: steady over the burn time, or in proportion to the thrust curve
    (`mdot = T m_p / I_tot`, so all the propellant is used)."""
    if motor.propellant_use == "constant-rate":
        return LinearBurnMass(
            LinearBurnMassConfig(
                propellant_mass_kg=motor.propellant_mass, burn_time_s=motor.burn_time
            )
        ).flow_rate
    thrust = thrust_from_curve(motor.thrust_curve)
    nodes = np.array(motor.thrust_curve.t, dtype=float)
    nodes = np.unique(
        np.concatenate([[0.0, motor.burn_time], nodes[(nodes > 0) & (nodes < motor.burn_time)]])
    )
    impulse = float(np.trapezoid(thrust(nodes), nodes))  # exact for a piecewise-linear curve
    flow = FromCurveMass(
        FromCurveMassConfig(
            specific_impulse_s=impulse / (STANDARD_GRAVITY_M_S2 * motor.propellant_mass)
        )
    )

    def flow_rate(t: Any) -> np.ndarray:
        burning = (np.asarray(t) >= 0.0) & (np.asarray(t) <= motor.burn_time)
        return np.where(burning, flow.flow_rate(t, thrust(t)), 0.0)

    return flow_rate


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

    def drag_coefficient(self, mach: np.ndarray) -> np.ndarray:
        """`C_D` of the bare body at zero angle of attack."""
        flow = FlowState(mach=mach, angle_of_attack=np.zeros_like(mach))
        return np.asarray(self._aero.coefficients(flow, ControlState(values={})).drag)

    def flow(self, altitude: np.ndarray, speed: np.ndarray) -> BodyFlow:
        """Density and speed of sound are read at the altitude. Mach is taken as 0 for the drag
        when the atmosphere gives no speed of sound, which is safe only because
        `_require_speed_of_sound_if_aero_needs_mach` has shown before the run that the drag does
        not change with Mach."""
        state = self._atmosphere.state(np.asarray(altitude, dtype=float))
        return self.flow_in_air(state, speed)

    def flow_in_air(self, state: AtmosphereState, speed: np.ndarray) -> BodyFlow:
        """`flow` for air that is already worked out."""
        speed = np.asarray(speed, dtype=float)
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

    def drag_in_air(self, state: AtmosphereState, speed: np.ndarray) -> ModelOutput:
        """The same drag for air that is already worked out (`ForceSources.drag_in_air`)."""
        return self.flow_in_air(state, speed).drag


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
