"""QA tests for RP-033: list params in ModelSelection, a geometry-built Mach table in a flight
(own scipy reference: rail + inclined + above sea level + Mach > 1), early Mach/atmosphere check.
"""

from __future__ import annotations

import math
import tomllib
import warnings
from pathlib import Path
from typing import Any

import numpy as np
import pydantic
import pytest
from scipy.integrate import solve_ivp

from rocket_physics.config.scenario import Scenario
from rocket_physics.config.selection import ModelSelection
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference
from rocket_physics.models.aerodynamics.openrocket.tables import (
    DEFAULT_MACH_GRID,
    build_linearized_aero_config,
    build_tabulated_aero_config,
)
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.protocols import AeroCoefficients
from rocket_physics.models.registry import ModelInfo, ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight_from_scenario

DEMO = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"
G = 9.80665
STRONG = [1000.0, 1500.0, 1500.0, 1200.0, 0.0]
SUPERSONIC = [3000.0, 4000.0, 4000.0, 3200.0, 0.0]
CURVE_T = [0.0, 0.5, 1.0, 1.5, 2.0]


def _demo() -> dict[str, Any]:
    return tomllib.loads(DEMO.read_text(encoding="utf-8"))


def _registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


# -- 1. ModelSelection.params ---------------------------------------------------------------


@pytest.mark.parametrize(
    ("value", "expected_type"),
    [(True, bool), (1, int), (1.5, float), ("1.5", str), ([1, 2], list), ([], list)],
)
def test_scalar_params_keep_their_type_and_lists_stay_lists(
    value: Any, expected_type: type
) -> None:
    stored = ModelSelection(family="f", name="n", params={"k": value}).params["k"]
    assert type(stored) is expected_type


def test_int_list_is_stored_as_floats() -> None:
    stored = ModelSelection(family="f", name="n", params={"k": [1, 2]}).params["k"]
    assert stored == [1.0, 2.0]
    assert all(type(item) is float for item in stored)


@pytest.mark.parametrize("bad", [[[1.0], [2.0]], ["a"], [None], {"a": 1.0}])
def test_nested_or_non_numeric_lists_are_rejected(bad: Any) -> None:
    with pytest.raises(pydantic.ValidationError):
        ModelSelection(family="f", name="n", params={"k": bad})


def test_toml_table_with_integer_array_entries_validates_in_a_scenario() -> None:
    data = _demo()
    text = 'name = "tabulated"\nparams = { mach = [0, 1, 3], cx = [0.4, 0.5, 0.6] }\n'
    data["rocket"]["aero"] = tomllib.loads(text)
    scenario = Scenario.validate(data)
    assert scenario.rocket.aero.params["mach"] == [0.0, 1.0, 3.0]


def test_scenario_with_a_full_geometry_table_round_trips_through_json() -> None:
    data = _demo()
    scenario = Scenario.validate(data)
    flow = FlowReference.from_atmosphere(
        Isa(IsaConfig()), 100.0, scenario.rocket.geometry.total_length
    )
    table = build_tabulated_aero_config(scenario.rocket.geometry, flow, mach=DEFAULT_MACH_GRID)
    data["rocket"]["aero"] = {"name": "tabulated", "params": table.model_dump(exclude_none=True)}
    scenario = Scenario.validate(data)
    again = Scenario.model_validate_json(scenario.model_dump_json())
    assert again == scenario
    assert len(again.rocket.aero.params["mach"]) == len(DEFAULT_MACH_GRID)


# -- 2. end to end against an own scipy integration ------------------------------------------


def _own_flight(
    data: dict[str, Any], cx_of_mach: Any, *, sea_level_sound: bool = False
) -> dict[str, float]:
    """Own d=2 reference: rail phase, then the free gravity turn; ISA troposphere, local Mach."""
    motor, rocket, site = data["motor"], data["rocket"], data["site"]
    t_s, f_s = motor["thrust_curve"]["t"], motor["thrust_curve"]["F"]
    burn, prop = motor["burn_time"], motor["propellant_mass"]
    m0 = rocket["dry_mass"] + prop
    area = rocket["reference_area"]
    th0, rail = math.radians(site["rail_elevation"]), site["rail_length"]
    t0, p0, r_gas, lapse = 288.15, 101325.0, 287.05287, -0.0065
    expo = -G / (lapse * r_gas)

    def drag(h: float, v: float) -> float:
        temp = t0 + lapse * h
        rho = p0 * (temp / t0) ** expo / (r_gas * temp)
        a_sound = math.sqrt(1.4 * r_gas * (t0 if sea_level_sound else temp))
        return 0.5 * rho * v * abs(v) * area * cx_of_mach(abs(v) / a_sound)

    def thrust(t: float) -> float:
        return float(np.interp(t, t_s, f_s))

    def mass(t: float) -> float:
        return m0 - prop * min(t, burn) / burn

    def on_rail(t: float, y: np.ndarray) -> list[float]:
        s, v = y
        force = (
            thrust(t) - drag(site["elevation"] + s * math.sin(th0), v) - mass(t) * G * math.sin(th0)
        )
        return [0.0, 0.0] if (v <= 0 and s <= 0 and force <= 0) else [v, force / mass(t)]

    def left(t: float, y: np.ndarray) -> float:
        return float(y[0] - rail)

    left.terminal = True  # type: ignore[attr-defined]
    left.direction = 1  # type: ignore[attr-defined]
    s1 = solve_ivp(
        on_rail, [0, 60], [0.0, 0.0], events=left, rtol=1e-10, atol=1e-10, max_step=0.005
    )
    t_rel, (s_rel, v_rel) = s1.t_events[0][0], s1.y_events[0][0]

    def free(t: float, y: np.ndarray) -> list[float]:
        _, h, v, th = y
        return [
            v * math.cos(th),
            v * math.sin(th),
            (thrust(t) - drag(h, v)) / mass(t) - G * math.sin(th),
            -G * math.cos(th) / v,
        ]

    def top(t: float, y: np.ndarray) -> float:
        return float(y[2] * math.sin(y[3]))

    top.terminal = True  # type: ignore[attr-defined]
    top.direction = -1  # type: ignore[attr-defined]
    y_rel = [s_rel * math.cos(th0), site["elevation"] + s_rel * math.sin(th0), v_rel, th0]
    s2 = solve_ivp(free, [t_rel, 200], y_rel, events=top, rtol=1e-10, atol=1e-10, max_step=0.005)
    return {"apogee": float(s2.y[1].max()), "x": float(s2.y[0, -1]), "exit_v": float(v_rel)}


def _table_scenario(thrust: list[float], elevation: float, rail_el: float) -> tuple[Any, Any]:
    data = _demo()
    data["motor"]["thrust_curve"]["F"] = thrust
    data["site"].update(elevation=elevation, rail_elevation=rail_el)
    data["environment"]["atmosphere"] = {"name": "isa"}
    scenario = Scenario.validate(data)
    flow = FlowReference.from_atmosphere(
        Isa(IsaConfig()), elevation, scenario.rocket.geometry.total_length
    )
    table = build_tabulated_aero_config(scenario.rocket.geometry, flow, mach=DEFAULT_MACH_GRID)
    data["rocket"]["aero"] = {"name": "tabulated", "params": table.model_dump(exclude_none=True)}
    return data, table


@pytest.mark.parametrize(
    ("thrust", "elevation", "rail_el", "crosses_mach_1"),
    [
        (STRONG, 1500.0, 60.0, False),
        (SUPERSONIC, 2000.0, 70.0, True),
        (SUPERSONIC, 0.0, 85.0, True),
    ],
)
def test_inclined_rail_flight_above_sea_level_matches_own_scipy(
    thrust: list[float], elevation: float, rail_el: float, crosses_mach_1: bool
) -> None:
    data, table = _table_scenario(thrust, elevation, rail_el)
    result = run_flight_from_scenario(
        Scenario.validate(data), _registry(), d=2, flight_duration_s=200.0
    )
    reference = _own_flight(data, lambda m: float(np.interp(m, table.mach, table.cx)))

    assert result.metrics["apogee"] == pytest.approx(reference["apogee"], abs=0.5)
    assert result.metrics["rail_exit_speed"] == pytest.approx(reference["exit_v"], abs=0.01)
    trajectory = result.trajectory
    top = int(np.argmax(trajectory.altitude[0]))
    x = trajectory.y[0, top, trajectory.layout.slices["x"]][0]
    assert x == pytest.approx(reference["x"], abs=1.5)
    if crosses_mach_1:
        # speed of sound at 11 km is ~295 m/s: the flight is supersonic by the local value
        assert result.metrics["apogee"] > elevation + 2000.0


def test_local_speed_of_sound_matters_and_the_package_uses_it() -> None:
    """A reference with the sea-level speed of sound everywhere differs by metres; the package
    follows the local one."""
    data, table = _table_scenario(SUPERSONIC, 2000.0, 70.0)
    result = run_flight_from_scenario(
        Scenario.validate(data), _registry(), d=2, flight_duration_s=200.0
    )
    local = _own_flight(data, lambda m: float(np.interp(m, table.mach, table.cx)))["apogee"]
    wrong = _own_flight(
        data, lambda m: float(np.interp(m, table.mach, table.cx)), sea_level_sound=True
    )["apogee"]
    assert abs(local - wrong) > 5.0
    assert abs(result.metrics["apogee"] - local) < 0.5 < abs(result.metrics["apogee"] - wrong)


# -- 4. early failure --------------------------------------------------------------------------


class _EmptyConfig(pydantic.BaseModel):
    pass


class _StepAero:
    """Mach dependent (cd 0.3 below Mach 1, 0.6 above) but answers a number for a NaN Mach."""

    def __init__(self, config: _EmptyConfig) -> None:
        del config

    def coefficients(self, flow: Any, controls: Any) -> AeroCoefficients:
        drag = np.where(flow.mach < 1.0, 0.3, 0.6)
        return AeroCoefficients(drag=drag, lift=np.zeros_like(drag))


class _RaisingAero(_StepAero):
    def coefficients(self, flow: Any, controls: Any) -> AeroCoefficients:
        raise ValueError("boom")


class _NanAero(_StepAero):
    def coefficients(self, flow: Any, controls: Any) -> AeroCoefficients:
        drag = np.full_like(np.asarray(flow.mach, dtype=float), np.nan)
        return AeroCoefficients(drag=drag, lift=np.zeros_like(drag))


def _run_with(aero: dict[str, Any], atmosphere: dict[str, Any], registry: ModelRegistry) -> float:
    data = _demo()
    data["environment"]["atmosphere"] = atmosphere
    data["rocket"]["aero"] = aero
    result = run_flight_from_scenario(
        Scenario.validate(data), registry, d=1, flight_duration_s=30.0
    )
    return result.metrics["apogee"]


CONSTANT_ATM = {"name": "constant", "params": {"density_kg_m3": 1.225}}
TABLE = {"name": "tabulated", "params": {"mach": [0.1, 3.0], "cx": [0.4, 0.6]}}
LINEARIZED = {"name": "linearized", "params": {"c_x0": 0.3, "c_z_alpha": 2.0}}


def test_tabulated_with_constant_atmosphere_fails_early() -> None:
    with pytest.raises(ModelError, match="speed of sound"):
        _run_with(TABLE, CONSTANT_ATM, _registry())


@pytest.mark.parametrize("atmosphere", [CONSTANT_ATM, {"name": "isa"}])
def test_linearized_runs_with_either_atmosphere(atmosphere: dict[str, Any]) -> None:
    assert _run_with(LINEARIZED, atmosphere, _registry()) > 100.0


def test_tabulated_with_isa_runs() -> None:
    assert _run_with(TABLE, {"name": "isa"}, _registry()) > 100.0


def _registry_with(name: str, factory: Any) -> ModelRegistry:
    registry = _registry()
    registry.register(
        ModelInfo(
            family="aerodynamics",
            name=name,
            title=name,
            docs_label="x",
            config_model=_EmptyConfig,
            factory=factory,
        )
    )
    return registry


def test_custom_mach_dependent_model_is_caught_even_if_it_answers_for_nan() -> None:
    registry = _registry_with("step", _StepAero)
    with pytest.raises(ModelError, match="speed of sound"):
        _run_with({"name": "step"}, CONSTANT_ATM, registry)


def test_custom_mach_dependent_model_runs_with_an_atmosphere_that_has_a_speed_of_sound() -> None:
    registry = _registry_with("step", _StepAero)
    assert _run_with({"name": "step"}, {"name": "isa"}, registry) > 100.0


def test_a_model_that_raises_for_the_probe_gives_a_clear_model_error() -> None:
    registry = _registry_with("broken", _RaisingAero)
    with pytest.raises(ModelError, match="could not evaluate"):
        _run_with({"name": "broken"}, CONSTANT_ATM, registry)


def test_a_model_that_answers_nan_for_a_finite_mach_gives_a_clear_model_error() -> None:
    registry = _registry_with("nan", _NanAero)
    with pytest.raises(ModelError, match="not finite"):
        _run_with({"name": "nan"}, CONSTANT_ATM, registry)


def test_flat_table_does_not_need_mach_and_runs_with_a_constant_atmosphere() -> None:
    flat = {"name": "tabulated", "params": {"mach": [0.1, 3.0], "cx": [0.4, 0.4]}}
    apogee = _run_with(flat, CONSTANT_ATM, _registry())
    same = _run_with(
        {"name": "linearized", "params": {"c_x0": 0.4, "c_z_alpha": 2.0}},
        CONSTANT_ATM,
        _registry(),
    )
    assert math.isfinite(apogee)
    assert apogee == pytest.approx(same)


# -- 5. table builder ---------------------------------------------------------------------------


def _scenario_geometry() -> tuple[Any, FlowReference]:
    scenario = Scenario.validate(_demo())
    flow = FlowReference.from_atmosphere(
        Isa(IsaConfig()), 0.0, scenario.rocket.geometry.total_length
    )
    return scenario.rocket.geometry, flow


def test_table_from_mach_zero_is_finite_and_positive() -> None:
    geometry, flow = _scenario_geometry()
    table = build_tabulated_aero_config(geometry, flow, mach=np.array([0.0, 0.5, 1.0, 2.0]))
    assert np.all(np.isfinite(table.cx)) and min(table.cx) > 0.0


@pytest.mark.parametrize("bad", [np.float64(0.5), np.array([[0.1, 0.2]]), np.array([0.1, 0.1])])
def test_table_rejects_scalar_2d_and_repeated_grid(bad: Any) -> None:
    geometry, flow = _scenario_geometry()
    with pytest.raises(ModelError):
        build_tabulated_aero_config(geometry, flow, mach=bad)


def test_no_warning_for_a_geometry_without_a_shoulder_even_if_supersonic() -> None:
    geometry, flow = _scenario_geometry()
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        build_tabulated_aero_config(geometry, flow, mach=DEFAULT_MACH_GRID)


def test_linearized_builder_refuses_a_supersonic_reference_loudly() -> None:
    geometry, flow = _scenario_geometry()
    with pytest.raises(ModelError):
        build_linearized_aero_config(geometry, flow, reference_mach=1.5)
