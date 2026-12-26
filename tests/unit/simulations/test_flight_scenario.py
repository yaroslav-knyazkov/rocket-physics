"""`run_flight_from_scenario` and the model resolution behind it (`simulations/scenario_models.py`):
the initial state a `Scenario` implies, the drag built from the resolved atmosphere and
aerodynamics, and whole flights of the demo scenario against independent references."""

from __future__ import annotations

import json
import math
import tomllib
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from flight_helpers import G, climb_rate, run_along_rail
from scipy.integrate import solve_ivp
from tolerances import REGRESSION

from rocket_physics.config.scenario import Scenario
from rocket_physics.errors import ConfigError, ModelError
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
from rocket_physics.simulations.flight import run_flight_from_scenario
from rocket_physics.simulations.scenario_models import drag_from_models

DEMO_ROCKET_TOML = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"


def _load_demo_rocket_data() -> dict[str, Any]:
    return tomllib.loads(DEMO_ROCKET_TOML.read_text(encoding="utf-8"))


def _scenario_from(data: dict[str, Any]) -> Scenario:
    return Scenario.validate(data)  # type: ignore[return-value]


def _builtin_registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


def _run(data: dict[str, Any], duration: float) -> Any:
    return run_flight_from_scenario(
        _scenario_from(data), _builtin_registry(), flight_duration_s=duration
    )


# -- the initial state comes from the scenario ------------------------------------------------


def test_the_flight_starts_at_rest_on_the_pad_with_the_rail_direction_and_full_mass() -> None:
    result = _run(_load_demo_rocket_data(), 1.0)
    trajectory = result.trajectory
    # rail_elevation = 85 deg, rail_azimuth = 90 deg, dry mass 5.0 + propellant 0.5, elevation 100 m
    np.testing.assert_array_equal(trajectory.y[0, 0, 0:6], 0.0)
    assert trajectory.y[0, 0, 6] == pytest.approx(5.5)
    assert trajectory.altitude[0, 0] == pytest.approx(100.0)
    assert trajectory.aux["axis_elevation"][0, 0] == pytest.approx(math.radians(85.0))
    assert trajectory.aux["axis_azimuth"][0, 0] == pytest.approx(math.radians(90.0))


def test_the_rail_length_of_the_site_gives_a_rail_exit_speed() -> None:
    scenario = _scenario_from(_load_demo_rocket_data())
    assert scenario.site.rail_length == pytest.approx(3.0)  # fixture precondition
    result = run_flight_from_scenario(scenario, _builtin_registry(), flight_duration_s=1.0)
    assert "rail_exit_speed" in result.metrics


def test_a_named_thrust_curve_is_a_model_error() -> None:
    data = _load_demo_rocket_data()
    data["motor"]["thrust_curve"] = {"kind": "named", "name": "some-motor-that-does-not-resolve"}
    with pytest.raises(ModelError):
        _run(data, 1.0)


def test_a_6dof_scenario_runs_and_stores_the_14_column_layout() -> None:
    data = _load_demo_rocket_data()
    data["dynamics"] = "6dof"
    data["rocket"]["rigid_body"] = {
        "c_mq": -25.0,
        "c_lp": -0.5,
        "normal_force": "table",
        "normal_force_table": {"mach": [0.0, 3.0], "c_n_alpha": [12.0] * 2, "x_cp": [1.0] * 2},
    }
    data["motor"]["propellant_inertia"] = {"roll": 0.0004, "pitch": 0.02}
    trajectory = _run(data, 1.0).trajectory
    assert trajectory.layout.kind == "6dof"
    assert trajectory.y.shape[-1] == 14


@pytest.mark.parametrize("dynamics", ["planar", "6dof"])
def test_a_rigid_body_scenario_without_its_rigid_body_keys_is_a_config_error(
    dynamics: str,
) -> None:
    data = _load_demo_rocket_data()
    data["dynamics"] = dynamics
    with pytest.raises(ConfigError, match=r"rocket\.rigid_body"):
        _run(data, 1.0)


def test_a_version_1_scenario_is_refused_with_what_to_change() -> None:
    data = _load_demo_rocket_data()
    data["schema_version"] = 1
    with pytest.raises(ConfigError, match=r"change it to schema_version = 2"):
        _scenario_from(data)


# -- drag from the resolved atmosphere and aerodynamics -----------------------------------------


def _demo_drag() -> Callable[[float, np.ndarray, np.ndarray], Any]:
    atmosphere = ConstantAtmosphere(ConstantAtmosphereConfig(density_kg_m3=1.225))
    aero = LinearizedAero(LinearizedAeroConfig(c_x0=0.3, c_z_alpha=2.0))
    return drag_from_models(atmosphere, aero, reference_area=0.02)


def test_drag_matches_the_hand_computed_dynamic_pressure_formula() -> None:
    # D = 0.5 * rho * V^2 * S_ref * C_X0 = 0.5 * 1.225 * 50^2 * 0.02 * 0.3 = 9.1875 N
    np.testing.assert_allclose(_demo_drag()(0.0, np.array([100.0]), np.array([50.0])), [9.1875])


def test_drag_is_zero_at_zero_speed() -> None:
    np.testing.assert_allclose(_demo_drag()(0.0, np.array([100.0]), np.array([0.0])), [0.0])


def test_drag_broadcasts_over_an_ensemble_array() -> None:
    speed = np.array([0.0, 50.0, 100.0])
    result = _demo_drag()(0.0, np.full(3, 100.0), speed)
    np.testing.assert_allclose(result, 0.5 * 1.225 * speed**2 * 0.02 * 0.3)


def test_the_scenarios_own_drag_slows_the_vehicle_down() -> None:
    data = _load_demo_rocket_data()
    data["site"]["rail_elevation"] = 90.0
    with_drag = _run(data, 3.0)
    data["rocket"]["aero"]["params"]["c_x0"] = 0.0
    without_drag = _run(data, 3.0)
    assert with_drag.trajectory.speed[0, -1] < without_drag.trajectory.speed[0, -1]


# -- whole flights of the demo scenario ---------------------------------------------------------


def test_the_demo_flight_matches_the_numbers_of_the_previous_V_theta_model() -> None:
    """Frozen from the V/theta/psi point mass before it was removed, at 0.01 s: there is no
    independent reference for this 85 degree rail with the scenario's own atmosphere and aero.
    The landing was then read by linear interpolation between samples (error ~3e-6 s at 0.01 s);
    it is now located by bisection, so it differs from the frozen numbers by about that much."""
    result = _run(_load_demo_rocket_data(), 120.0)
    rtol = REGRESSION.rtol
    # 158.749008511 before the burnout step was fixed (+5e-5 m since).
    assert result.metrics["apogee"] == pytest.approx(158.74906213793724, rel=rtol)
    assert result.metrics["apogee_time"] == pytest.approx(4.44)
    assert result.metrics["rail_exit_speed"] == pytest.approx(10.008529884, rel=rtol)
    landing = result.landings[0]
    assert landing is not None
    interpolation_rtol = 1e-5
    assert landing.time == pytest.approx(7.924992432789877, rel=interpolation_rtol)
    assert landing.speed == pytest.approx(33.449903326469915, rel=interpolation_rtol)
    assert landing.ground_range == pytest.approx(28.305138140675815, rel=interpolation_rtol)
    assert landing.north == pytest.approx(0.0, abs=1e-9)  # the rail points due East


def test_the_result_has_apogee_above_ground_and_the_landing_and_is_json_safe() -> None:
    result = _run(_load_demo_rocket_data(), 120.0)
    assert result.apogee_agl[0] == pytest.approx(result.metrics["apogee"] - 100.0)
    assert result.metrics["apogee_agl"] == pytest.approx(result.apogee_agl[0])
    payload = json.loads(json.dumps(result.to_dict()))
    assert payload["landings"][0]["east"] == pytest.approx(result.landings[0].east)


def test_a_run_that_ends_before_landing_has_no_landing() -> None:
    result = _run(_load_demo_rocket_data(), 3.0)
    assert result.landings == (None,)
    assert json.loads(json.dumps(result.to_dict()))["landings"] == [None]


# -- vertical descent: drag opposes the fall, the speed settles at terminal velocity ------------


def test_vertical_flight_descends_to_terminal_velocity_without_step_failure() -> None:
    rho, cd, area, mass = 1.225, 0.3, 0.02, 5.5
    k = 0.5 * rho * cd * area
    v_terminal = math.sqrt(mass * G / k)
    result = run_along_rail(
        np.linspace(0.0, 80.0, 8001),
        pos0=(0.0, 0.0, -5000.0),  # 5 km above the ground, which is at the pad
        speed0=100.0,
        mass=mass,
        drag=lambda t, h, v: k * np.asarray(v) ** 2,
    )
    landing = result.landings[0]
    assert landing is not None
    flying = result.trajectory.t < landing.time  # after touch-down the member rests
    rate = climb_rate(result)[0, flying]
    assert np.all(np.isfinite(result.trajectory.y))
    assert landing.speed == pytest.approx(v_terminal, rel=1e-3)
    assert np.all(rate >= -v_terminal * (1 + 1e-9))  # never faster than terminal


def test_exactly_vertical_and_nearly_vertical_flights_agree_on_apogee_and_impact() -> None:
    """Rail elevation 90 degrees and 90 degrees less 1e-4 rad are the same physical flight."""
    k = 0.5 * 1.225 * 0.3 * 0.02
    t_grid = np.linspace(0.0, 60.0, 6001)
    outcome = {}
    for name, elevation in (("exact", 90.0), ("near", math.degrees(math.pi / 2 - 1e-4))):
        r = run_along_rail(
            t_grid,
            h0=1000.0,
            speed0=150.0,
            elevation=elevation,
            drag=lambda t, h, v: k * np.asarray(v) ** 2,
        )
        h = r.trajectory.altitude[0]
        impact = int(np.argmax((h < 0.0) & (np.arange(h.size) > np.argmax(h))))
        outcome[name] = (h.max(), t_grid[impact], r.trajectory.speed[0, impact])
    np.testing.assert_allclose(outcome["exact"], outcome["near"], rtol=2e-3)


# -- altitude-dependent atmosphere + a drag table built from the rocket's own geometry ----------

STRONG_THRUST_N = [3000.0, 4000.0, 4000.0, 3200.0, 0.0]  # takes the demo rocket past Mach 1.5


def _strong_motor_scenario_data(atmosphere: dict[str, Any], aero: dict[str, Any]) -> dict[str, Any]:
    data = _load_demo_rocket_data()
    data["motor"]["thrust_curve"]["F"] = STRONG_THRUST_N
    data["environment"]["atmosphere"] = atmosphere
    data["rocket"]["aero"] = aero
    data["site"]["rail_elevation"] = 90.0
    return data


def _apogee(data: dict[str, Any]) -> float:
    return float(_run(data, 60.0).trajectory.altitude[0].max())


def _drag_table_for(data: dict[str, Any]) -> TabulatedAeroConfig:
    scenario = _scenario_from(data)
    flow = FlowReference.from_atmosphere(
        Isa(IsaConfig()),
        scenario.site.elevation,
        scenario.rocket.geometry.total_length,
    )
    return build_tabulated_aero_config(scenario.rocket.geometry, flow, mach=DEFAULT_MACH_GRID)


def _max_mach(result: Any) -> float:
    """Highest Mach number reached, by the local ISA speed of sound at each point."""
    sound = Isa(IsaConfig()).state(result.trajectory.altitude[0]).speed_of_sound
    return float(np.max(result.trajectory.speed[0] / sound))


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
    assert _max_mach(_run(data, 60.0)) > 1.5


def test_an_inclined_rail_flight_with_the_geometry_table_crosses_mach_one() -> None:
    table = _drag_table_for(_load_demo_rocket_data())
    data = _strong_motor_scenario_data(
        {"name": "isa"}, {"name": "tabulated", "params": table.model_dump(exclude_none=True)}
    )
    data["site"]["rail_elevation"] = 75.0
    inclined = _run(data, 200.0)
    assert _max_mach(inclined) > 1.2
    assert inclined.landings[0] is not None and inclined.landings[0].ground_range > 1000.0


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


# -- AD-6: the axial source of a rigid-body scenario ----------------------------------------------


def _rigid_models(rigid_body: dict[str, Any]) -> Any:
    from rocket_physics.simulations.scenario_models import (
        resolve_scenario_models,
        rigid_body_from_scenario,
    )

    data = _load_demo_rocket_data()
    data["dynamics"] = "planar"
    data["rocket"]["rigid_body"] = {
        "c_mq": -25.0,
        "normal_force": "table",
        "normal_force_table": {"mach": [0.0, 3.0], "c_n_alpha": [12.0] * 2, "x_cp": [1.0] * 2},
        **rigid_body,
    }
    data["motor"]["propellant_inertia"] = {"roll": 0.0004, "pitch": 0.02}
    scenario = _scenario_from(data)
    models = resolve_scenario_models(scenario, _builtin_registry())
    return rigid_body_from_scenario(scenario, models), data


def test_a_rigid_body_scenario_defaults_to_the_openrocket_axial_coefficient() -> None:
    from rocket_physics.dynamics.loads import OpenRocketAxial

    rigid, _ = _rigid_models({})
    assert isinstance(rigid.axial, OpenRocketAxial)
    # at 17 degrees the axial coefficient is 1.3 times the zero-angle drag
    mach = np.array([0.0])
    ratio = rigid.axial(mach, np.array([math.radians(17.0)])) / rigid.axial(mach, np.array([0.0]))
    assert ratio[0] == pytest.approx(1.3)


def test_a_user_axial_table_replaces_the_default_and_is_read_in_degrees() -> None:
    from rocket_physics.dynamics.loads import TableAxialAero

    table = {
        "mach": [0.0, 1.0],
        "alpha_deg": [0.0, 90.0, 180.0],
        "c_a": [[0.5, 0.0, -0.5], [0.6, 0.0, -0.6]],
    }
    rigid, _ = _rigid_models({"axial": "table", "axial_table": table})
    assert isinstance(rigid.axial, TableAxialAero)
    got = rigid.axial(np.array([0.5, 0.0, 1.0]), np.array([math.radians(45.0), 0.0, math.pi]))
    np.testing.assert_allclose(got, [0.275, 0.5, -0.6], atol=1e-12)  # bilinear: 0.55/2 at 45 deg
    with pytest.raises(ModelError, match="180 deg"):
        rigid.axial(np.array([1.5]), np.array([0.0]))


def test_a_planar_flight_with_a_user_axial_table_runs() -> None:
    table = {
        "mach": [0.0, 3.0],
        "alpha_deg": [0.0, 180.0],
        "c_a": [[0.6, -0.6], [0.6, -0.6]],
    }
    _, data = _rigid_models({"axial": "table", "axial_table": table})
    trajectory = _run(data, 2.0).trajectory
    assert trajectory.y.shape[-1] == 14
    assert np.all(np.isfinite(trajectory.y))
