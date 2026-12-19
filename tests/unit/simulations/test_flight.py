"""simulations/flight.py: `run_flight` -- the pure integration-point core (§7, RP-008). Returns
a `SimulationResult`; never writes (I2). Seam under test: `run_flight(layout, y0, t_grid, ...)`
taking already-resolved model callables. The second half of this file tests the other seam one
layer up, `run_flight_from_scenario(scenario, registry, ...)` -- the Scenario-translation logic
(theta0/psi0/mass0, rail_length->rail_exit_speed, named-thrust-curve error path) that DEF-1
(`dev/docs/qa-report-stage1.md`) flagged as covered only incidentally, through
`tests/unit/test_api.py`'s one happy-path end-to-end test.
"""

from __future__ import annotations

import json
import math
import tomllib
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.rhs_planar import make_planar_rhs
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.linearized import LinearizedAero, LinearizedAeroConfig
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference
from rocket_physics.models.aerodynamics.openrocket.tables import (
    DEFAULT_MACH_GRID,
    build_tabulated_aero_config,
)
from rocket_physics.models.aerodynamics.tabulated import TabulatedAeroConfig
from rocket_physics.models.atmosphere.constant import ConstantAtmosphere, ConstantAtmosphereConfig
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import (
    _aero_drag_from_models,
    run_flight,
    run_flight_from_scenario,
)
from rocket_physics.types.state import point_state

G = 9.80665

DEMO_ROCKET_TOML = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"


def _zero_thrust_drag_vacuum_kwargs(**overrides):
    kwargs = dict(
        gravity_magnitude=lambda h: np.full_like(np.asarray(h, dtype=float), G),
        thrust=lambda t: 0.0,
        drag=lambda t, h, v: 0.0,
        mass_flow_rate=lambda t: 0.0,
    )
    kwargs.update(overrides)
    return kwargs


def test_run_flight_returns_a_populated_simulation_result_for_a_vertical_launch() -> None:
    layout = point_state(d=1)
    y0 = np.array([[0.0, 50.0, 5.5]])  # h, V, mass
    t_grid = np.linspace(0.0, 10.0, 2001)
    result = run_flight(layout, y0, t_grid, **_zero_thrust_drag_vacuum_kwargs())

    assert result.trajectory.y.shape == (1, 2001, layout.n_state)
    assert result.metrics["apogee"] > 0.0
    assert result.metrics["apogee_time"] > 0.0


def test_run_flight_populates_provenance() -> None:
    layout = point_state(d=1)
    y0 = np.array([[0.0, 50.0, 5.5]])
    t_grid = np.linspace(0.0, 1.0, 11)
    result = run_flight(
        layout,
        y0,
        t_grid,
        seed=42,
        schema_version=7,
        model_selection={"gravity": "constant"},
        **_zero_thrust_drag_vacuum_kwargs(),
    )
    provenance = result.provenance
    assert provenance.package_version
    assert provenance.schema_version == 7
    assert provenance.seed == 42
    assert provenance.model_selection == {"gravity": "constant"}
    assert provenance.integrator_name == "FixedStepRK4"
    assert provenance.step_size == pytest.approx(0.1)


def test_run_flight_result_to_dict_round_trips_through_json() -> None:
    layout = point_state(d=1)
    y0 = np.array([[0.0, 50.0, 5.5]])
    t_grid = np.linspace(0.0, 1.0, 11)
    result = run_flight(layout, y0, t_grid, **_zero_thrust_drag_vacuum_kwargs())
    payload = json.loads(json.dumps(result.to_dict()))
    assert payload["trajectory"]["layout"]["kind"] == "point"
    assert payload["metrics"]["apogee"] == result.metrics["apogee"]
    assert payload["provenance"]["seed"] == result.provenance.seed


def test_run_flight_includes_rail_exit_speed_only_when_rail_length_is_given() -> None:
    layout = point_state(d=1)
    y0 = np.array([[0.0, 50.0, 5.5]])
    t_grid = np.linspace(0.0, 1.0, 11)

    without_rail = run_flight(layout, y0, t_grid, **_zero_thrust_drag_vacuum_kwargs())
    assert "rail_exit_speed" not in without_rail.metrics

    with_rail = run_flight(layout, y0, t_grid, rail_length=3.0, **_zero_thrust_drag_vacuum_kwargs())
    assert "rail_exit_speed" in with_rail.metrics


# -- D3 + I3: N identical members yield identical trajectories (determinism) --------------------


def test_n_identical_members_yield_n_identical_trajectories() -> None:
    layout = point_state(d=1)
    n_members = 100
    y0 = np.tile(np.array([[0.0, 50.0, 5.5]]), (n_members, 1))
    t_grid = np.linspace(0.0, 1.0, 101)
    result = run_flight(layout, y0, t_grid, **_zero_thrust_drag_vacuum_kwargs())

    assert result.trajectory.y.shape[0] == n_members
    for member in range(1, n_members):
        np.testing.assert_array_equal(result.trajectory.y[member], result.trajectory.y[0])


# -- d=1, d=2, d=3 agree for a purely vertical scenario ------------------------------------------


def test_d1_d2_d3_agree_on_altitude_and_speed_for_a_purely_vertical_scenario() -> None:
    t_grid = np.linspace(0.0, 1.0, 101)
    results = {}
    for d in (1, 2, 3):
        layout = point_state(d=d)
        y0 = np.zeros((1, layout.n_state))
        y0[0, layout.slices["h"]] = 0.0
        y0[0, layout.slices["V"]] = 50.0
        y0[0, layout.slices["mass"]] = 5.5
        if d >= 2:
            y0[0, layout.slices["theta"]] = math.pi / 2  # vertical: theta0 = pi/2
        # x0/y0/psi0 default to zero, which is what "purely vertical" means here.
        results[d] = run_flight(layout, y0, t_grid, **_zero_thrust_drag_vacuum_kwargs())

    h1, h2, h3 = (results[d].trajectory.altitude for d in (1, 2, 3))
    v1, v2, v3 = (results[d].trajectory.speed for d in (1, 2, 3))
    np.testing.assert_allclose(h1, h2, atol=1e-9)
    np.testing.assert_allclose(h1, h3, atol=1e-9)
    np.testing.assert_allclose(v1, v2, atol=1e-9)
    np.testing.assert_allclose(v1, v3, atol=1e-9)


# -- `run_flight_from_scenario`: Scenario -> initial-state translation (DEF-1) ------------------


def _load_demo_rocket_data() -> dict[str, Any]:
    return tomllib.loads(DEMO_ROCKET_TOML.read_text(encoding="utf-8"))


def _demo_scenario_from(data: dict[str, Any]) -> Scenario:
    return Scenario.validate(data)


def _builtin_registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


def test_run_flight_from_scenario_derives_theta0_psi0_mass0_from_the_scenario() -> None:
    data = _load_demo_rocket_data()
    scenario = _demo_scenario_from(data)
    layout = point_state(d=3)

    result = run_flight_from_scenario(scenario, _builtin_registry(), d=3, flight_duration_s=1.0)
    y0 = result.trajectory.y[0, 0, :]

    # rail_elevation=85 deg, rail_azimuth=90 deg, dry_mass=5.0 + propellant_mass=0.5 (fixture).
    assert y0[layout.slices["theta"]][0] == pytest.approx(math.radians(85.0))
    assert y0[layout.slices["psi"]][0] == pytest.approx(math.radians(90.0))
    assert y0[layout.slices["mass"]][0] == pytest.approx(5.5)
    assert y0[layout.slices["h"]][0] == pytest.approx(100.0)  # site.elevation
    assert y0[layout.slices["V"]][0] == pytest.approx(0.0)  # ignition


def test_run_flight_from_scenario_omits_psi0_for_d2_but_still_sets_theta0() -> None:
    data = _load_demo_rocket_data()
    scenario = _demo_scenario_from(data)
    layout = point_state(d=2)

    result = run_flight_from_scenario(scenario, _builtin_registry(), d=2, flight_duration_s=1.0)
    y0 = result.trajectory.y[0, 0, :]

    assert y0[layout.slices["theta"]][0] == pytest.approx(math.radians(85.0))
    assert "psi" not in layout.slices


def test_run_flight_from_scenario_includes_rail_exit_speed_from_site_rail_length() -> None:
    data = _load_demo_rocket_data()
    scenario = _demo_scenario_from(data)
    assert scenario.site.rail_length == pytest.approx(3.0)  # fixture precondition

    result = run_flight_from_scenario(scenario, _builtin_registry(), flight_duration_s=1.0)

    assert "rail_exit_speed" in result.metrics


def test_run_flight_from_scenario_raises_model_error_on_a_named_thrust_curve() -> None:
    data = _load_demo_rocket_data()
    data["motor"]["thrust_curve"] = {"kind": "named", "name": "some-motor-that-does-not-resolve"}
    scenario = _demo_scenario_from(data)

    with pytest.raises(ModelError):
        run_flight_from_scenario(scenario, _builtin_registry(), flight_duration_s=1.0)


def test_run_flight_from_scenario_raises_model_error_for_dynamics_planar() -> None:
    """Regression test (§16): `run_flight_from_scenario` used to ignore `Scenario.dynamics`
    entirely and always run point-mass physics. A scenario declaring `dynamics="planar"` must
    now fail loudly via `resolve_dynamics`'s M2 stub (`make_planar_rhs`), not silently return a
    `SimulationResult` built from M1 equations under the wrong layout's name.

    Matches on the M2 stub's own deferred-model message, not just `ModelError` generically --
    `run_flight`'s *default* `rhs_factory` (`make_point_mass_rhs`) also raises `ModelError` for a
    `"planar"` layout (its own `layout.kind != "point"` guard), so a bare
    `pytest.raises(ModelError)` cannot tell "the resolved M2 stub ran" apart from "the resolved
    factory was never forwarded and the point-mass default's unrelated guard fired instead"."""
    data = _load_demo_rocket_data()
    data["dynamics"] = "planar"
    scenario = _demo_scenario_from(data)

    with pytest.raises(ModelError, match="M2"):
        run_flight_from_scenario(scenario, _builtin_registry(), flight_duration_s=1.0)


def test_run_flight_from_scenario_actually_invokes_the_resolved_rhs_factory(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Spies on `dynamics/select.py`'s own `make_planar_rhs` reference to pin down that
    `run_flight_from_scenario` forwards `resolve_dynamics`'s factory into `run_flight`, rather
    than falling through to `run_flight`'s default `make_point_mass_rhs` -- which would raise a
    *different*, misleading `ModelError` for the same scenario by coincidence (rhs_point.py's own
    layout-kind guard), without ever calling the resolved M2 stub."""
    data = _load_demo_rocket_data()
    data["dynamics"] = "planar"
    scenario = _demo_scenario_from(data)

    calls: list[Any] = []

    def spy_make_planar_rhs(layout: Any, **kwargs: Any) -> Any:
        calls.append(layout)
        return make_planar_rhs(layout, **kwargs)

    monkeypatch.setattr("rocket_physics.dynamics.select.make_planar_rhs", spy_make_planar_rhs)

    with pytest.raises(ModelError):
        run_flight_from_scenario(scenario, _builtin_registry(), flight_duration_s=1.0)

    assert calls, "make_planar_rhs (the factory resolve_dynamics returned) was never called"


# -- `_aero_drag_from_models`: aerodynamics.tex:137's zero-drag-hard-wiring fix -----------------


def test_aero_drag_from_models_matches_the_hand_computed_dynamic_pressure_formula() -> None:
    # D = q_bar * S_ref * C_X0 = 0.5 * rho * V^2 * S_ref * C_X0
    #   = 0.5 * 1.225 * 50.0**2 * 0.02 * 0.3 = 9.1875 N
    atmosphere = ConstantAtmosphere(ConstantAtmosphereConfig(density_kg_m3=1.225))
    aero = LinearizedAero(LinearizedAeroConfig(c_x0=0.3, c_z_alpha=2.0))
    drag = _aero_drag_from_models(atmosphere, aero, reference_area=0.02)

    result = drag(0.0, np.array([100.0]), np.array([50.0]))

    np.testing.assert_allclose(result, [9.1875])


def test_aero_drag_from_models_is_zero_at_zero_speed() -> None:
    atmosphere = ConstantAtmosphere(ConstantAtmosphereConfig(density_kg_m3=1.225))
    aero = LinearizedAero(LinearizedAeroConfig(c_x0=0.3, c_z_alpha=2.0))
    drag = _aero_drag_from_models(atmosphere, aero, reference_area=0.02)

    result = drag(0.0, np.array([100.0]), np.array([0.0]))

    np.testing.assert_allclose(result, [0.0])


def test_aero_drag_from_models_broadcasts_over_an_ensemble_array() -> None:
    atmosphere = ConstantAtmosphere(ConstantAtmosphereConfig(density_kg_m3=1.225))
    aero = LinearizedAero(LinearizedAeroConfig(c_x0=0.3, c_z_alpha=2.0))
    drag = _aero_drag_from_models(atmosphere, aero, reference_area=0.02)

    speed = np.array([0.0, 50.0, 100.0])
    result = drag(0.0, np.full(3, 100.0), speed)

    expected = 0.5 * 1.225 * speed**2 * 0.02 * 0.3
    np.testing.assert_allclose(result, expected)


def test_run_flight_from_scenario_decelerates_more_with_nonzero_drag_than_without() -> None:
    """End-to-end confirmation that drag is no longer hard-wired to zero: the demo fixture's own
    aero params (c_x0=0.3) must slow the vehicle down relative to an otherwise-identical run with
    c_x0=0.0 -- both runs reuse the existing `demo_rocket.toml` fixture, just one field changed."""
    data = _load_demo_rocket_data()
    with_drag = run_flight_from_scenario(
        _demo_scenario_from(data), _builtin_registry(), d=1, flight_duration_s=3.0
    )

    data["rocket"]["aero"]["params"]["c_x0"] = 0.0
    without_drag = run_flight_from_scenario(
        _demo_scenario_from(data), _builtin_registry(), d=1, flight_duration_s=3.0
    )

    speed_with_drag = with_drag.trajectory.speed[0, -1]
    speed_without_drag = without_drag.trajectory.speed[0, -1]
    assert speed_with_drag < speed_without_drag


# -- vertical descent: drag must oppose the fall, V settles at terminal velocity ------------------


@pytest.mark.parametrize("d", [1, 2, 3])
def test_vertical_flight_descends_to_terminal_velocity_without_step_failure(d: int) -> None:
    rho, cd, area, mass = 1.225, 0.3, 0.02, 5.5
    k = 0.5 * rho * cd * area
    v_terminal = math.sqrt(mass * G / k)
    layout = point_state(d=d)
    y0 = np.zeros((1, layout.n_state))
    y0[0, layout.slices["h"]] = 5000.0
    y0[0, layout.slices["V"]] = 100.0
    y0[0, layout.slices["mass"]] = mass
    if d >= 2:
        y0[0, layout.slices["theta"]] = math.pi / 2  # exactly vertical
    t_grid = np.linspace(0.0, 80.0, 8001)
    result = run_flight(
        layout,
        y0,
        t_grid,
        **_zero_thrust_drag_vacuum_kwargs(drag=lambda t, h, v: k * np.asarray(v) ** 2),
    )
    speed = result.trajectory.speed[0]
    assert np.all(np.isfinite(result.trajectory.y))
    assert speed[-1] == pytest.approx(-v_terminal, rel=1e-3)
    assert np.all(speed >= -v_terminal * (1 + 1e-9))  # never faster than terminal


def test_exactly_vertical_and_nearly_vertical_flights_agree_on_apogee_and_impact() -> None:
    """theta0 = pi/2 exactly (V goes negative on descent) and pi/2 - 1e-4 (theta flips through
    the apogee, V stays positive) are the same physical flight: apogee and impact must match."""
    k = 0.5 * 1.225 * 0.3 * 0.02
    t_grid = np.linspace(0.0, 60.0, 6001)
    layout = point_state(d=2)
    outcome = {}
    for name, theta0 in (("exact", math.pi / 2), ("near", math.pi / 2 - 1e-4)):
        y0 = np.zeros((1, layout.n_state))
        y0[0, layout.slices["h"]] = 1000.0
        y0[0, layout.slices["V"]] = 150.0
        y0[0, layout.slices["theta"]] = theta0
        y0[0, layout.slices["mass"]] = 5.5
        r = run_flight(
            layout,
            y0,
            t_grid,
            **_zero_thrust_drag_vacuum_kwargs(drag=lambda t, h, v: k * np.asarray(v) ** 2),
        )
        h = r.trajectory.altitude[0]
        impact = int(np.argmax((h < 0.0) & (np.arange(h.size) > np.argmax(h))))
        outcome[name] = (h.max(), t_grid[impact], abs(r.trajectory.speed[0, impact]))
    # The near-vertical theta flip at apogee happens within ~1e-4 s, far below the 0.01 s step, so
    # impact time agrees only to a few steps (reported as a known limitation), not to 1e-4.
    np.testing.assert_allclose(outcome["exact"], outcome["near"], rtol=2e-3)


# -- altitude-dependent atmosphere + a drag table built from the rocket's own geometry ----------

STRONG_THRUST_N = [3000.0, 4000.0, 4000.0, 3200.0, 0.0]  # takes the demo rocket past Mach 1.5


def _strong_motor_scenario_data(atmosphere: dict[str, Any], aero: dict[str, Any]) -> dict[str, Any]:
    data = _load_demo_rocket_data()
    data["motor"]["thrust_curve"]["F"] = STRONG_THRUST_N
    data["environment"]["atmosphere"] = atmosphere
    data["rocket"]["aero"] = aero
    return data


def _apogee(data: dict[str, Any]) -> float:
    result = run_flight_from_scenario(
        _demo_scenario_from(data), _builtin_registry(), d=1, flight_duration_s=60.0
    )
    return float(result.trajectory.altitude[0].max())


def _drag_table_for(data: dict[str, Any]) -> TabulatedAeroConfig:
    scenario = _demo_scenario_from(data)
    flow = FlowReference.from_atmosphere(
        Isa(IsaConfig()),
        scenario.site.elevation,
        scenario.rocket.geometry.total_length,
    )
    return build_tabulated_aero_config(scenario.rocket.geometry, flow, mach=DEFAULT_MACH_GRID)


def _max_mach(result: Any) -> float:
    """Highest Mach number reached, by the local ISA speed of sound at each point."""
    altitude = result.trajectory.altitude[0]
    speed = np.abs(result.trajectory.speed[0])
    sound = Isa(IsaConfig()).state(altitude).speed_of_sound
    return float(np.max(speed / sound))


def _scipy_vertical_apogee(data: dict[str, Any], c_x: Callable[[float], float]) -> float:
    """Independent reference: vertical flight, ISA troposphere, linear mass burn, thrust table."""
    motor, rocket = data["motor"], data["rocket"]
    t_samples, f_samples = motor["thrust_curve"]["t"], motor["thrust_curve"]["F"]
    burn_time, propellant = motor["burn_time"], motor["propellant_mass"]
    mass0 = rocket["dry_mass"] + propellant

    def rhs(t: float, y: np.ndarray) -> list[float]:
        h, v = y
        temperature = 288.15 - 0.0065 * h
        density = 101325.0 * (temperature / 288.15) ** 5.25588 / (287.05287 * temperature)
        sound = math.sqrt(1.4 * 287.05287 * temperature)
        drag = 0.5 * density * v * abs(v) * rocket["reference_area"] * c_x(abs(v) / sound)
        mass = mass0 - propellant * min(t, burn_time) / burn_time
        return [v, (np.interp(t, t_samples, f_samples) - drag) / mass - G]

    def turns_over(t: float, y: np.ndarray) -> float:
        return y[1]

    turns_over.terminal = True  # type: ignore[attr-defined]
    turns_over.direction = -1  # type: ignore[attr-defined]
    solution = solve_ivp(
        rhs,
        [0.0, 60.0],
        [data["site"]["elevation"], 0.0],
        events=turns_over,
        rtol=1e-9,
        atol=1e-9,
        max_step=0.01,
    )
    return float(solution.y[0].max())


def test_drag_table_from_geometry_lowers_the_apogee_by_the_transonic_drag_rise() -> None:
    table = _drag_table_for(_load_demo_rocket_data())
    subsonic_cx = float(np.interp(0.3, table.mach, table.cx))
    # TOML has no null: the unused `cz`/`alpha_z` are left out of the params.
    table_params = table.model_dump(exclude_none=True)
    tabulated = _strong_motor_scenario_data(
        {"name": "isa"}, {"name": "tabulated", "params": table_params}
    )
    constant_cx = _strong_motor_scenario_data(
        {"name": "isa"},
        {"name": "linearized", "params": {"c_x0": subsonic_cx, "c_z_alpha": 2.0}},
    )

    apogee_table = _apogee(tabulated)
    apogee_constant = _apogee(constant_cx)

    # The flight passes Mach 1 where the table's drag is far above its subsonic value.
    assert apogee_table < apogee_constant - 100.0
    reference = _scipy_vertical_apogee(
        tabulated, lambda mach: float(np.interp(mach, table.mach, table.cx))
    )
    assert apogee_table == pytest.approx(reference, abs=0.5)
    assert apogee_constant == pytest.approx(
        _scipy_vertical_apogee(constant_cx, lambda mach: subsonic_cx), abs=0.5
    )


def test_the_strong_motor_flight_really_crosses_mach_one() -> None:
    table = _drag_table_for(_load_demo_rocket_data())
    data = _strong_motor_scenario_data(
        {"name": "isa"}, {"name": "tabulated", "params": table.model_dump(exclude_none=True)}
    )
    result = run_flight_from_scenario(
        _demo_scenario_from(data), _builtin_registry(), d=1, flight_duration_s=60.0
    )

    assert _max_mach(result) > 1.5


@pytest.mark.parametrize("d", [2, 3])
def test_inclined_rail_flight_with_the_geometry_table_crosses_mach_one_and_agrees_across_d(
    d: int,
) -> None:
    table = _drag_table_for(_load_demo_rocket_data())
    data = _strong_motor_scenario_data(
        {"name": "isa"}, {"name": "tabulated", "params": table.model_dump(exclude_none=True)}
    )
    data["site"]["rail_elevation"] = 75.0
    scenario = _demo_scenario_from(data)
    registry = _builtin_registry()

    result = run_flight_from_scenario(scenario, registry, d=d, flight_duration_s=200.0)
    reference = run_flight_from_scenario(scenario, registry, d=2, flight_duration_s=200.0)

    assert _max_mach(result) > 1.2
    assert float(result.trajectory.altitude[0].max()) == pytest.approx(
        float(reference.trajectory.altitude[0].max()), abs=1.0
    )


def test_a_mach_table_with_an_atmosphere_without_speed_of_sound_fails_before_the_run() -> None:
    data = _strong_motor_scenario_data(
        {"name": "constant", "params": {"density_kg_m3": 1.225}},
        {"name": "tabulated", "params": {"mach": [0.1, 3.0], "cx": [0.4, 0.6]}},
    )

    with pytest.raises(ModelError, match="speed of sound"):
        _apogee(data)


def test_a_mach_independent_aero_model_still_runs_with_a_constant_atmosphere() -> None:
    data = _load_demo_rocket_data()  # constant atmosphere + linearized aero

    assert _apogee(data) > data["site"]["elevation"]
