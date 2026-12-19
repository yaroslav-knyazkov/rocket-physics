"""`simulations/flight.py` -- L3: one nominal flight (§7). `run_flight` is the pure integration
point ("the thinnest path through every layer", RP-008): model callables + initial state + step
grid in, a `SimulationResult` out -- it returns, it never writes (I2).

`run_flight_from_scenario` is the thin Scenario-resolution wrapper `simulations/registry.py`
registers as `"flight"`: it resolves a validated `Scenario` and a `ModelRegistry` into the
callables/initial-state `run_flight` needs, so the pure core above never has to know about
`config/` or the registry at all. `api.py` only validates and dispatches (§6.2) -- all the
Scenario-translation judgment calls below belong to RP-008, not to `config/`'s existing schema
(out of this ticket's module boundary), and are called out individually:

- **`d` and `n_members` have no `Scenario` field.** Neither RP-004's `Scenario` nor any of its
  sub-models carries a spatial-dimension or ensemble-size knob. `run_flight_from_scenario` takes
  them as explicit keyword arguments (`d=3`, `n_members=1` by default) -- a forward note for a
  later ticket to add properly to the schema, not a silent omission.
- **Initial conditions are derived from the Scenario, not a free input.** A real flight starts at
  ignition: `V0=0`, `h0=Site.elevation`, `mass0=Rocket.dry_mass+Motor.propellant_mass`,
  `theta0`/`psi0` from `Site.rail_elevation`/`rail_azimuth` (`dynamics/frames.py`). This also
  means every Scenario-driven run starts exactly at the `V->0` singularity `rhs_point.py` must
  guard -- not a corner case, the normal case. That is why a scenario run always goes through
  the launch-rail phase (`run_flight`'s `rail_length`, from `Site.rail_length`): M1 is never
  integrated from rest, so the guard is not what holds the attitude at ignition.
- **Thrust comes from `Motor.thrust_curve` directly, not the model registry.** `Motor` has no
  `ModelSelection` field for a thrust family (unlike `Environment.atmosphere/wind/gravity`), so
  there is nothing to resolve against `models.registry`'s `"thrust"` entries here -- those exist
  for direct/standalone use (e.g. `tests/analytic/test_vacuum_ballistic.py`), independently of
  any `Scenario`. Only `kind="samples"` is supported (linear interpolation over the given
  samples); `kind="named"` is meant to already be resolved to `"samples"` by `loaders/` before
  the config is built (`config/motor.py`'s own docstring), so reaching this function with
  `"named"` is caller misuse and raises `ModelError`.
- **Mass flow comes from `models/mass/linear_burn.py`, built directly from `Motor`** (same
  reasoning as thrust: no `ModelSelection` field exists for the mass family either).
- **Drag now comes from a real aero adapter** (`aerodynamics.tex:137`'s own (b) classification:
  self-contained wiring, no protocol change). `Environment.atmosphere` and `Rocket.aero` are
  each resolved against `registry` by the same one-lookup-per-family pattern as
  `gravity_magnitude`/`gravity_direction` below, and composed by `_aero_drag_from_models` into
  one `drag(t, v)` callable: axial force is `dynamics/forces.py::drag_force` fed by the resolved
  `AeroModel.coefficients(FlowState(..., angle_of_attack=0.0), ...)` -- `angle_of_attack=0.0` is
  exact, not a simplification, since M1 is zero-AoA by construction (§5.4.1). The drag callable is
  `drag(t, altitude, V)`: density and `speed_of_sound` (for Mach) are read at the vehicle's
  current altitude above sea level, in every RK4 stage. `ConstantAtmosphere` returns the same
  density at any altitude and leaves `speed_of_sound` `None`; Mach is then
  taken as `0.0`, which is safe because a pre-run probe has shown the drag does not depend on it.
- **`Environment.gravity` is the only family actually resolved against `models.registry`** --
  as two separate lookups, `gravity_magnitude` and `gravity_direction` (§17, D2 option A),
  composed into one `CompositeGravity` so the rest of this function (and `run_flight` itself)
  keeps calling a single `gravity_adapter.magnitude`. `Environment.wind` and `Control.sensor`
  are validated (shape-only) but never looked up or used -- M1 has no side force and no
  control/actuation (§5.4.1).
- **Flight duration is a fixed, generous constant**, not derived from an apogee/ground-impact
  event (no event-based "run until X" exists at this layer, §4.2 -- `FixedStepRK4` always
  integrates the whole supplied grid). Good enough for `api.run_simulation` to be wired up and
  functional; a real duration estimate is a later ticket's job.
- **`Scenario.dynamics` is resolved through `dynamics/select.py::resolve_dynamics`**, not
  hardcoded to `point_state(d=d)` + `make_point_mass_rhs` as it used to be (§16 -- closing a
  real gap, not a design choice: `dynamics` was validated but never read). `run_flight_from_
  scenario` calls `resolve_dynamics` itself and passes the resulting `rhs_factory` down into
  `run_flight` as a new keyword parameter, rather than having `run_flight` call `resolve_
  dynamics` or take an already-built `rhs` -- this is the option that touches zero of `run_
  flight`'s existing parameters (every direct caller of `run_flight` keeps working unchanged,
  via the new parameter's default). The initial-condition block above (`V0`/`h0`/`theta0`/`psi0`)
  is still point-layout-only -- it is skipped (not adapted) for `"planar"`/`"6dof"`, since those
  layouts have no such fields and `rhs_factory` raises `ModelError` before `run_flight` ever
  integrates, making any initial state irrelevant for them.

All of the above are RP-008's own judgment calls (the ticket's module boundary excludes
`config/`), flagged in its report rather than reconciled silently.
"""

from __future__ import annotations

import functools
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any

import numpy as np

import rocket_physics
from rocket_physics.config.motor import ThrustCurveSpec
from rocket_physics.config.scenario import Scenario
from rocket_physics.config.schema_version import CURRENT_SCHEMA_VERSION
from rocket_physics.dynamics.forces import drag_force
from rocket_physics.dynamics.frames import (
    rail_azimuth_to_heading,
    rail_elevation_to_flight_path_angle,
)
from rocket_physics.dynamics.rhs_point import (
    DEFAULT_V_EPS,
    DragFn,
    ModelOutput,
    make_point_mass_rail_rhs,
    make_point_mass_rhs,
    rail_travel,
)
from rocket_physics.dynamics.select import RHSFactory, resolve_dynamics
from rocket_physics.errors import ModelError
from rocket_physics.metrics import flight as flight_metrics
from rocket_physics.models.gravity.composite import CompositeGravity
from rocket_physics.models.mass.linear_burn import LinearBurnMass, LinearBurnMassConfig
from rocket_physics.models.protocols import AeroModel, AtmosphereModel, ControlState, FlowState
from rocket_physics.models.registry import ModelRegistry
from rocket_physics.numerics.grid import make_step_grid
from rocket_physics.numerics.integrator import RHS
from rocket_physics.numerics.rk4 import FixedStepRK4
from rocket_physics.progress import NullSink, ProgressSink
from rocket_physics.types.results import Provenance, SimulationResult
from rocket_physics.types.state import State
from rocket_physics.types.trajectory import EventLog, Trajectory

#: A fixed, generous flight-duration ceiling for `run_flight_from_scenario` -- see this module's
#: own docstring ("Flight duration is a fixed, generous constant").
DEFAULT_FLIGHT_DURATION_S = 120.0


#: Bisection tolerance (s) of the in-step rail-release time. The release state is re-integrated
#: with RK4 over the sub-step, so the residual error is this tolerance times the along-rail speed
#: (~1e-11 m): negligible against the RK4 step error, and independent of the step size.
RAIL_RELEASE_TIME_TOL_S = 1e-12


def _integrate_with_rail(
    layout: State,
    free_rhs: RHS,
    rail_rhs_for: Callable[..., RHS],
    y0: np.ndarray,
    t_grid: np.ndarray,
    rail_length: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Integrate on `t_grid` with a launch-rail phase per member: `rail_rhs_for(origin=...)`
    until the travel along the rail reaches `rail_length`, then `free_rhs` (M1) for good.

    Release is a per-member flag (`on_rail`, only ever cleared, so a vehicle that comes back
    near the pad is never re-captured). The step in which a member reaches `rail_length` is split
    at the exact release time `tau` -- found by bisection on RK4 sub-steps of the rail RHS -- and
    the remainder `h - tau` is integrated with `free_rhs`; the output grid is unchanged. A
    member sliding back to the pad within a step is put back on it (`V = 0`, travel 0): that
    clamp is the only first-order (step-size) approximation of the phase, and only arises after
    a thrust shortfall. Returns `(t, y, exit_speed)`; `exit_speed[n]` is `V` at member n's
    release, NaN if it never left the rail."""
    n_members, n_state = y0.shape
    slices = layout.slices
    k = t_grid.shape[0]
    y = np.empty((n_members, k, n_state), dtype=float)
    y[:, 0, :] = y0
    on_rail = np.ones(n_members, dtype=bool)
    exit_speed = np.full(n_members, np.nan)
    integrator = FixedStepRK4()
    rail_rhs = rail_rhs_for(origin=y0)

    def combined(t: float, state: np.ndarray) -> np.ndarray:
        return np.where(on_rail[:, np.newaxis], rail_rhs(t, state), free_rhs(t, state))

    current = y0
    for step in range(k - 1):
        if not on_rail.any():
            rest = integrator.integrate(free_rhs, current, t_grid[step:])
            y[:, step + 1 :, :] = rest.y[:, 1:, :]
            break
        t_lo, t_hi = float(t_grid[step]), float(t_grid[step + 1])
        nxt = integrator.integrate(combined, current, t_grid[step : step + 2]).y[:, 1, :].copy()
        travel = rail_travel(layout, nxt, y0)

        for member in np.flatnonzero(on_rail & (travel < 0.0)):
            for name in ("h", "x", "y"):  # back on the pad, at rest
                if name in slices:
                    nxt[member, slices[name]] = y0[member, slices[name]]
            nxt[member, slices["V"]] = 0.0

        for member in np.flatnonzero(on_rail & (travel >= rail_length)):
            origin = y0[member : member + 1]
            member_rail_rhs = rail_rhs_for(origin=origin)
            y_lo = current[member : member + 1]

            def rail_step(tau: float) -> np.ndarray:
                grid = np.array([t_lo, t_lo + tau])
                return integrator.integrate(member_rail_rhs, y_lo, grid).y[:, 1, :]

            lo, hi = 0.0, t_hi - t_lo
            while hi - lo > RAIL_RELEASE_TIME_TOL_S:
                mid = 0.5 * (lo + hi)
                if rail_travel(layout, rail_step(mid), origin)[0] >= rail_length:
                    hi = mid
                else:
                    lo = mid
            y_release = rail_step(hi)
            exit_speed[member] = y_release[0, slices["V"]][0]
            on_rail[member] = False
            if t_hi - (t_lo + hi) > 0.0:
                grid = np.array([t_lo + hi, t_hi])
                y_release = integrator.integrate(free_rhs, y_release, grid).y[:, 1, :]
            nxt[member] = y_release[0]

        y[:, step + 1, :] = nxt
        current = nxt
    return np.asarray(t_grid, dtype=float), y, exit_speed


def run_flight(
    layout: State,
    y0: np.ndarray,
    t_grid: np.ndarray,
    *,
    gravity_magnitude: Callable[[np.ndarray], np.ndarray],
    thrust: Callable[[float], ModelOutput],
    drag: DragFn,
    mass_flow_rate: Callable[[Any], ModelOutput],
    rail_length: float | None = None,
    model_selection: Mapping[str, str] | None = None,
    seed: int = 0,
    schema_version: int = CURRENT_SCHEMA_VERSION,
    integrator_name: str = "FixedStepRK4",
    v_eps: float = DEFAULT_V_EPS,
    progress: ProgressSink | None = None,
    rhs_factory: RHSFactory = make_point_mass_rhs,
) -> SimulationResult:
    """The pure integration point: assemble the layout's RHS, integrate it with `FixedStepRK4`,
    and package the result (§5.2). `rail_exit_speed` is only computed (and only appears in
    `.metrics`) when `rail_length` is given -- the other two metrics (`apogee`, `apogee_time`)
    are always meaningful and always present.

    **Rail phase.** With `rail_length` given and a `"point"` layout, each member starts on the
    launch rail (`rail.tex` "Simplified"): attitude locked to `y0`'s `theta`/`psi`, motion along
    the rail only, held on the pad while the along-rail force is not positive, until its travel
    reaches `rail_length`; then `rhs_factory`'s RHS (M1) takes over with that `V`, permanently
    (`_integrate_with_rail`). `y0` is the ignition pose (travel is measured from it); a non-rest
    `V` in `y0` is simply the speed at the start of the rail. The release time inside a step is
    bisected to `RAIL_RELEASE_TIME_TOL_S`, and `rail_exit_speed` is the speed at that release (a
    member that never leaves reports its last-sample speed). **Without `rail_length` there is no
    rail phase and the run is the plain `rhs_factory` integration, exactly as before.**

    **Judgment call (§16):** `rhs_factory` defaults to `make_point_mass_rhs` (M1) so every
    existing direct caller of `run_flight` keeps working unchanged. `run_flight_from_scenario`
    resolves `Scenario.dynamics` via `dynamics/select.py::resolve_dynamics` and passes the
    resulting factory in explicitly -- `run_flight` itself never reads `Scenario.dynamics` or
    calls `resolve_dynamics`, keeping this function's existing parameter list untouched."""
    progress_sink = progress or NullSink()

    rhs = rhs_factory(
        layout,
        gravity_magnitude=gravity_magnitude,
        thrust=thrust,
        drag=drag,
        mass_flow_rate=mass_flow_rate,
        v_eps=v_eps,
    )
    exit_speed: np.ndarray | None = None
    if rail_length is not None and layout.kind == "point":
        # Rail phase (`rail.tex` "Simplified"): rail RHS until travel reaches `rail_length`, then
        # `rhs` (M1). Needs per-member release memory, hence a stepping loop here.
        rail_rhs_for = functools.partial(
            make_point_mass_rail_rhs,
            layout,
            gravity_magnitude=gravity_magnitude,
            thrust=thrust,
            drag=drag,
            mass_flow_rate=mass_flow_rate,
        )
        t_out, y_out, exit_speed = _integrate_with_rail(
            layout, rhs, rail_rhs_for, y0, t_grid, rail_length
        )
        trajectory = Trajectory(t=t_out, y=y_out, layout=layout)
    else:
        integrator_result = FixedStepRK4().integrate(rhs, y0, t_grid)
        trajectory = Trajectory(t=integrator_result.t, y=integrator_result.y, layout=layout)
    progress_sink.on_step(1.0, "flight complete")

    metrics: dict[str, float] = {
        "apogee": float(np.max(flight_metrics.apogee(trajectory))),
        "apogee_time": float(np.max(flight_metrics.apogee_time(trajectory))),
    }
    if exit_speed is not None:
        # Speed at the actual (refined) release; a member that never left the rail reports its
        # speed at the last sample, as `metrics.flight.rail_exit_speed` does.
        last_speed = trajectory.y[:, -1, layout.slices["V"]].squeeze(-1)
        metrics["rail_exit_speed"] = float(
            np.max(np.where(np.isnan(exit_speed), last_speed, exit_speed))
        )
    elif rail_length is not None:
        metrics["rail_exit_speed"] = float(
            np.max(flight_metrics.rail_exit_speed(trajectory, rail_length))
        )

    step_size = float(t_grid[1] - t_grid[0]) if t_grid.shape[0] > 1 else 0.0
    provenance = Provenance(
        package_version=rocket_physics.__version__,
        # §10 wants `git describe`; shelling out to git from a pure L3 function would be exactly
        # the kind of impure, out-of-process call Seam 4 exists to keep out of this layer -- a
        # later ticket supplies it from the caller's own environment, not from in here.
        git_describe="unknown",
        schema_version=schema_version,
        seed=seed,
        model_selection=dict(model_selection) if model_selection else {},
        integrator_name=integrator_name,
        step_size=step_size,
    )

    return SimulationResult(
        trajectory=trajectory,
        events=EventLog(),
        metrics=metrics,
        config_echo={},
        provenance=provenance,
    )


def _thrust_from_curve(thrust_curve: ThrustCurveSpec) -> Callable[[float], np.ndarray]:
    """`Motor.thrust_curve` -> a `thrust(t)` callable, by linear interpolation over the given
    samples. See this module's own docstring for why this reads `Motor.thrust_curve` directly
    rather than going through `models.registry`'s `"thrust"` family."""
    if thrust_curve.kind != "samples":
        raise ModelError(
            "run_flight_from_scenario: motor.thrust_curve.kind must be 'samples' here -- "
            "'named' curves are meant to already be resolved by loaders/ before the config is "
            "built (config/motor.py's own docstring)"
        )
    t_samples = np.asarray(thrust_curve.t, dtype=float)
    f_samples = np.asarray(thrust_curve.F, dtype=float)
    return lambda t: np.asarray(np.interp(t, t_samples, f_samples))


def _aero_drag_from_models(
    atmosphere: AtmosphereModel,
    aero: AeroModel,
    *,
    reference_area: float,
) -> DragFn:
    """Compose a resolved `AtmosphereModel` + `AeroModel` into the `drag(t, altitude, V)`
    callable `make_point_mass_rhs` consumes (`aerodynamics.tex:137`). Density and speed of sound
    are read at the vehicle's current altitude (above sea level), so they follow the flight.
    `angle_of_attack=0.0` is exact for M1 (§5.4.1, zero-AoA by construction), not a
    simplification.

    **Mach is `0.0` when `speed_of_sound` is `None`** (`ConstantAtmosphere` never sets it). That
    is only safe because `_require_speed_of_sound_if_aero_needs_mach` has already shown, before
    the run, that this aero model's drag does not change with Mach."""

    def drag(t: float, altitude: np.ndarray, v: np.ndarray) -> ModelOutput:
        del t  # unused: no aero adapter in this family is time-dependent (no actuation in M1)
        speed = np.asarray(v, dtype=float)
        atmo_state = atmosphere.state(np.asarray(altitude, dtype=float))
        speed_of_sound = atmo_state.speed_of_sound
        mach = speed / speed_of_sound if speed_of_sound is not None else np.zeros_like(speed)
        coefficients = aero.coefficients(
            FlowState(mach=mach, angle_of_attack=np.zeros_like(speed)),
            ControlState(values={}),
        )
        return drag_force(
            density=atmo_state.density,
            speed=speed,
            reference_area=reference_area,
            drag_coefficient=coefficients.drag,
        )

    return drag


_PROBE_MACH_NUMBERS = (0.3, 0.9, 1.1, 2.0)


def _require_speed_of_sound_if_aero_needs_mach(
    atmosphere: AtmosphereModel, aero: AeroModel, altitude: float
) -> None:
    """Fail before the run, not with a wrong drag halfway through it: an aero model whose drag
    depends on Mach needs an atmosphere that supplies a speed of sound. Probed by asking for the
    drag at zero angle of attack at a few finite Mach numbers (subsonic, transonic, supersonic):
    if the answers differ, the model needs Mach. A flat table does not, and is fine."""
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


@dataclass(frozen=True)
class ScenarioModels:
    """The model callables a `Scenario` resolves to, shared by every flight model."""

    gravity: CompositeGravity
    thrust: Callable[[float], np.ndarray]
    drag: DragFn
    mass_flow_rate: Callable[[Any], ModelOutput]
    selection: dict[str, str]


def resolve_scenario_models(scenario: Scenario, registry: ModelRegistry) -> ScenarioModels:
    """One registry lookup per family (gravity as magnitude + direction), composed as described in
    this module's docstring."""
    magnitude_entry = registry.get("gravity_magnitude", scenario.environment.gravity.magnitude.name)
    magnitude_adapter = magnitude_entry.factory(
        magnitude_entry.config_model(**scenario.environment.gravity.magnitude.params)
    )
    direction_entry = registry.get("gravity_direction", scenario.environment.gravity.direction.name)
    direction_adapter = direction_entry.factory(
        direction_entry.config_model(**scenario.environment.gravity.direction.params)
    )
    atmosphere_entry = registry.get("atmosphere", scenario.environment.atmosphere.name)
    atmosphere_adapter = atmosphere_entry.factory(
        atmosphere_entry.config_model(**scenario.environment.atmosphere.params)
    )
    aero_entry = registry.get("aerodynamics", scenario.rocket.aero.name)
    aero_adapter = aero_entry.factory(aero_entry.config_model(**scenario.rocket.aero.params))
    _require_speed_of_sound_if_aero_needs_mach(
        atmosphere_adapter, aero_adapter, scenario.site.elevation
    )
    return ScenarioModels(
        gravity=CompositeGravity(magnitude_adapter, direction_adapter),
        thrust=_thrust_from_curve(scenario.motor.thrust_curve),
        drag=_aero_drag_from_models(
            atmosphere_adapter, aero_adapter, reference_area=scenario.rocket.reference_area
        ),
        mass_flow_rate=LinearBurnMass(
            LinearBurnMassConfig(
                propellant_mass_kg=scenario.motor.propellant_mass,
                burn_time_s=scenario.motor.burn_time,
            )
        ).flow_rate,
        selection={
            "gravity_magnitude": scenario.environment.gravity.magnitude.name,
            "gravity_direction": scenario.environment.gravity.direction.name,
            "atmosphere": scenario.environment.atmosphere.name,
            "aerodynamics": scenario.rocket.aero.name,
        },
    )


def run_flight_from_scenario(
    scenario: Scenario,
    registry: ModelRegistry,
    progress: ProgressSink | None = None,
    *,
    d: int = 3,
    n_members: int = 1,
    flight_duration_s: float = DEFAULT_FLIGHT_DURATION_S,
) -> SimulationResult:
    """Resolve a validated `Scenario` (plus the real `ModelRegistry`) into `run_flight`'s inputs
    and run it. This is what `simulations/registry.py` registers as the `"flight"` entry's
    `run` callable, and so what `api.run_simulation("flight", ...)` ultimately calls. See this
    module's own docstring for the judgment calls behind every resolution choice below."""
    layout, rhs_factory = resolve_dynamics(scenario.dynamics, d=d)
    models = resolve_scenario_models(scenario, registry)

    y0 = np.zeros((n_members, layout.n_state))
    if layout.kind == "point":
        # Point-layout field names ("h"/"V"/"theta"/"psi") only exist on this layout --
        # `planar`/`6dof` have none of them (`types/state.py`'s field tuples differ entirely).
        # For those two kinds `rhs_factory` (the M2/M3 stub) raises `ModelError` as soon as
        # `run_flight` builds the RHS below, so `y0` is left as zeros rather than reaching for
        # point-specific slices that would raise the wrong exception (`KeyError`) first.
        y0[:, layout.slices["h"]] = scenario.site.elevation
        y0[:, layout.slices["V"]] = 0.0  # ignition: V=0 -- the rhs_point.py V->0 singularity
        y0[:, layout.slices["mass"]] = scenario.rocket.dry_mass + scenario.motor.propellant_mass
        if d >= 2:
            y0[:, layout.slices["theta"]] = rail_elevation_to_flight_path_angle(
                scenario.site.rail_elevation
            )
        if d == 3:
            y0[:, layout.slices["psi"]] = rail_azimuth_to_heading(scenario.site.rail_azimuth)

    t_grid = make_step_grid(
        0.0,
        flight_duration_s,
        max_step=scenario.integration.max_step,
        control_sample_rate_hz=scenario.integration.control_sample_rate_hz,
    )

    return run_flight(
        layout,
        y0,
        t_grid,
        gravity_magnitude=models.gravity.magnitude,
        thrust=models.thrust,
        drag=models.drag,
        mass_flow_rate=models.mass_flow_rate,
        rail_length=scenario.site.rail_length,
        model_selection=models.selection,
        seed=scenario.seed,
        schema_version=scenario.schema_version,
        v_eps=DEFAULT_V_EPS,
        progress=progress,
        rhs_factory=rhs_factory,
    )
