"""DE-R2: how much error does the reduction from 6DOF to a vertical plane cost?

A 6DOF flight of a TEST-ONLY rocket (invented round numbers, not any real vehicle) is the truth.
At several times of that flight its state is reduced (`reduce`, three methods) and the planar
3DOF and the planar point mass are flown to the apogee; the 3D point mass flown from the
unreduced state (R5) is the third predictor. The errors are against the 6DOF apogee, apogee time
and apogee position. What is *asserted* is only what `architecture-dof-ekf.md` §6.5 asserts; the
rest is written to `temporary/reduction_study.{csv,md}` for `dev/docs/reduction-error-study.md`.

Run: `pytest -m validation tests/validation/test_reduction.py` (opt-in, a few minutes).
"""

from __future__ import annotations

import csv
import functools
import tomllib
import warnings
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight, run_flight_from_scenario
from rocket_physics.simulations.reduction import METHODS, reduce
from rocket_physics.simulations.scenario_models import (
    ScenarioModels,
    dynamics_from_scenario,
    resolve_scenario_models,
)
from rocket_physics.types.results import SimulationResult

pytestmark = pytest.mark.validation

DEMO = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"
RAIL_AZIMUTH = 90.0  # the rail points East; wind "from 90" is a headwind
DURATION = 32.0  # s, the longest apogee time of the cases is ~25 s
STEP = 0.02  # s; the planar 3DOF predictor is slow (several s per run), so the grid is coarse
G = 9.80665

# -- the test-only rocket: ~18 kg at lift-off, 3 s burn, apogee a few km ----------------------
BURN_TIME = 3.0
RIGID_BODY = {
    "c_mq": -25.0,
    "c_lp": -0.5,
    "normal_force": "table",
    "normal_force_table": {"mach": [0.0, 3.0], "c_n_alpha": [5.0] * 2, "x_cp": [2.0] * 2},
}


def _rocket_data(dynamics: str, wind: dict[str, Any], tilt_deg: float) -> dict[str, Any]:
    data: dict[str, Any] = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["dynamics"] = dynamics
    rocket = data["rocket"]
    rocket.update(
        dry_mass=15.0,
        length=3.0,
        cg_dry=1.7,
        inertia_dry={"roll": 0.05, "pitch": 10.0, "yaw": 10.0},
    )
    rocket["geometry"]["forward_tube"]["length"] = 2.7
    rocket["geometry"]["fins"]["station"] = 2.9
    rocket["rigid_body"] = dict(RIGID_BODY)
    data["motor"].update(
        propellant_mass=3.0,
        burn_time=BURN_TIME,
        propellant_station=2.3,
        propellant_inertia={"roll": 0.004, "pitch": 0.9},
        thrust_curve={
            "kind": "samples",
            "t": [0.0, 0.75, 1.5, 2.25, 3.0],
            "F": [1800.0, 2000.0, 2000.0, 1800.0, 0.0],
        },
    )
    data["site"].update(rail_length=5.0, rail_azimuth=RAIL_AZIMUTH, rail_elevation=90.0 - tilt_deg)
    data["environment"]["wind"] = wind
    data["integration"]["max_step"] = STEP  # truth and predictors share this grid
    return data


# -- the cases -----------------------------------------------------------------------------


def _uniform(speed: float, from_deg: float) -> dict[str, Any]:
    return {"name": "uniform", "params": {"speed_m_s": speed, "direction_from_deg": from_deg}}


def _table(heights: list[float], speeds: list[float], from_deg: list[float]) -> dict[str, Any]:
    return {
        "name": "profile",
        "params": {"heights_m": heights, "speeds_m_s": speeds, "directions_from_deg": from_deg},
    }


@dataclass(frozen=True)
class Case:
    name: str
    wind: dict[str, Any]
    tilt_deg: float
    kind: str  # "none" | "uniform" | "profile": what the reduction is told about the wind
    group: str


ZERO = {"name": "zero"}
CASES: tuple[Case, ...] = (
    Case("nowind-tilt0", ZERO, 0.0, "none", "no wind"),
    Case("nowind-tilt5", ZERO, 5.0, "none", "no wind"),
    Case("nowind-tilt10", ZERO, 10.0, "none", "no wind"),
    Case("head5-tilt5", _uniform(5.0, 90.0), 5.0, "uniform", "uniform wind"),
    Case("tail5-tilt5", _uniform(5.0, 270.0), 5.0, "uniform", "uniform wind"),
    Case("cross5-tilt5", _uniform(5.0, 0.0), 5.0, "uniform", "uniform wind"),
    Case("cross10-tilt5", _uniform(10.0, 0.0), 5.0, "uniform", "uniform wind"),
    Case("cross5-tilt0", _uniform(5.0, 0.0), 0.0, "uniform", "uniform wind"),
    Case("cross5-tilt10", _uniform(5.0, 0.0), 10.0, "uniform", "uniform wind"),
    Case(
        "shear-cross-tilt5",
        _table([0.0, 4000.0], [1.0, 11.0], [0.0, 0.0]),
        5.0,
        "profile",
        "linear shear",
    ),
    Case(
        "shear-head-tilt5",
        _table([0.0, 4000.0], [1.0, 11.0], [90.0, 90.0]),
        5.0,
        "profile",
        "linear shear",
    ),
    Case(
        "profile-tilt0",
        _table(
            [0.0, 100.0, 300.0, 1000.0, 2000.0, 4000.0],
            [3, 5, 7, 10, 13, 16],
            [60, 70, 85, 100, 115, 130],
        ),
        0.0,
        "profile",
        "realistic profile",
    ),
    Case(
        "profile-tilt5",
        _table(
            [0.0, 100.0, 300.0, 1000.0, 2000.0, 4000.0],
            [3, 5, 7, 10, 13, 16],
            [60, 70, 85, 100, 115, 130],
        ),
        5.0,
        "profile",
        "realistic profile",
    ),
    Case(
        "profile-tilt10",
        _table(
            [0.0, 100.0, 300.0, 1000.0, 2000.0, 4000.0],
            [3, 5, 7, 10, 13, 16],
            [60, 70, 85, 100, 115, 130],
        ),
        10.0,
        "profile",
        "realistic profile",
    ),
)
CASE_BY_NAME = {c.name: c for c in CASES}

START_LABELS = ("rail+0.5s", "burnout", "mid-coast", "apogee-3s")


# -- running one case ----------------------------------------------------------------------


@functools.cache
def _registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


def _apogee_point(result: SimulationResult) -> tuple[float, float, np.ndarray]:
    """`(apogee altitude, its time, the horizontal position there)`."""
    y = result.trajectory.y[0]
    i = int(np.argmin(y[:, 2]))
    return float(-y[i, 2]), float(result.trajectory.t[i]), y[i, 0:2].copy()


def _fly(
    models: ScenarioModels,
    frame: Any,
    y0: np.ndarray,
    t_grid: np.ndarray,
    dynamics: Any,
    air_velocity: Any,
) -> SimulationResult:
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        return run_flight(
            frame,
            y0,
            t_grid,
            rail_direction=np.tile(rail_direction_ned(85.0, RAIL_AZIMUTH), (1, 1)),
            rail_length=None,
            gravity=models.gravity,
            thrust=models.thrust,
            drag=models.drag,
            mass_flow_rate=models.mass_flow_rate,
            air_velocity=air_velocity,
            atmosphere=models.atmosphere,
            thrust_at_altitude=models.thrust_at_altitude,
            drag_in_air=models.body.drag_in_air,
            burnout_time=BURN_TIME,
            dynamics=dynamics,
            stop_at="apogee",
        )


def _hint(case: Case, models: ScenarioModels, site_elevation: float) -> Any:
    """What the reduction is told of the wind. `reduce` reads a profile at the *altitude* of the
    frame (above sea level, `elevation + height above the pad`), while the wind model of the
    flight is a function of the height above the pad: the hint converts."""

    def profile(altitude: float) -> np.ndarray:
        down = -(altitude - site_elevation)
        return np.asarray(models.air_velocity(0.0, np.array([0.0, 0.0, down])), dtype=float)

    if case.kind == "none":
        return None
    if case.kind == "uniform":
        return profile(site_elevation)
    return profile


Row = dict[str, Any]


@functools.cache
def run_case(name: str) -> tuple[Row, ...]:
    """Every start time x method x predictor of one case, as rows of numbers."""
    case = CASE_BY_NAME[name]
    scenario = Scenario.validate(_rocket_data("6dof", case.wind, case.tilt_deg))
    registry = _registry()
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        truth = run_flight_from_scenario(scenario, registry, flight_duration_s=DURATION)
    h_true, t_true, xy_true = _apogee_point(truth)
    assert t_true < DURATION - 2.0, "the apogee must be inside the run"
    models = resolve_scenario_models(scenario, registry)
    rigid = dynamics_from_scenario(scenario, models).rigid  # type: ignore[attr-defined]
    frame = truth.trajectory.frame
    t = truth.trajectory.t
    y = truth.trajectory.y[0]
    off_rail = int(np.argmax(np.linalg.norm(y[:, 0:3], axis=1) > 5.0 + 0.1))
    starts = {
        "rail+0.5s": float(t[off_rail]) + 0.5,
        "burnout": BURN_TIME,
        "mid-coast": 0.5 * (BURN_TIME + t_true),
        "apogee-3s": t_true - 3.0,
    }
    hint = _hint(case, models, scenario.site.elevation)
    rows: list[Row] = []

    def row(
        label: str, tr: float, method: str, predictor: str, result: SimulationResult, extra: Row
    ) -> None:
        h, ta, xy = _apogee_point(result)
        rows.append(
            {
                "case": name,
                "group": case.group,
                "start": label,
                "t_r": round(tr, 3),
                "method": method,
                "predictor": predictor,
                "e_h": h - h_true,
                "e_t": ta - t_true,
                "e_xy": float(np.linalg.norm(xy - xy_true)),
                "h_pred": h,
                "h_true": h_true,
                **extra,
            }
        )

    for label, tr in starts.items():
        k = int(np.searchsorted(t, tr))
        grid = t[k:]
        state = y[k]
        tk = float(t[k])
        # R5: the 3D point mass from the unreduced state, in the true wind.
        r5 = _fly(models, frame, state[np.newaxis, 0:7], grid, None, models.air_velocity)
        row(label, tk, "-", "3D point mass (R5)", r5, {})
        h_r5 = _apogee_point(r5)[0]
        vacuum = -state[2] + max(-state[5], 0.0) ** 2 / (2.0 * G)
        for method in METHODS:
            start = reduce(state, hint, method, t=tk, frame=frame, rail_azimuth_deg=RAIL_AZIMUTH)
            rep = start.report
            extra = {
                "crosswind": rep.crosswind_dropped,
                "v_ground_across": rep.ground_velocity_dropped,
                "v_air_across": rep.air_velocity_dropped,
                "sideslip_deg": float(np.degrees(rep.sideslip_dropped)),
                "airspeed": rep.airspeed,
                "airspeed_planar": rep.airspeed_planar,
                "eps_D": np.nan if rep.shear_bound is None else rep.shear_bound,
                "drag_loss": vacuum - h_r5,
                "h_r5": h_r5,
                "fallback": rep.fallback or "",
            }
            air = start.air_velocity(frame)
            planar = _fly(models, frame, start.y0, grid, start.dynamics(rigid), air)
            row(label, tk, method, "planar 3DOF", planar, extra)
            pm = _fly(models, frame, start.point_state, grid, None, air)
            row(label, tk, method, "planar point mass", pm, extra)
    return tuple(rows)


def _pick(rows: tuple[Row, ...], start: str, method: str, predictor: str) -> Row:
    (found,) = [
        r
        for r in rows
        if r["start"] == start and r["method"] == method and r["predictor"] == predictor
    ]
    return found


def _all_rows() -> list[Row]:
    return [r for c in CASES for r in run_case(c.name)]


# -- what is asserted (§6.5) ---------------------------------------------------------------

NO_WIND = [c.name for c in CASES if c.group == "no wind"]
UNIFORM = [c.name for c in CASES if c.group == "uniform wind"]
SHEAR = [c.name for c in CASES if c.kind == "profile"]
AFTER_BURNOUT = ("burnout", "mid-coast", "apogee-3s")


@pytest.mark.parametrize("name", NO_WIND)
def test_without_wind_every_method_reproduces_the_6dof_apogee(name: str) -> None:
    """§6.5 case (1): the identity. The planar 3DOF reduced from a no-wind 6DOF flight in its
    vertical plane gives the 6DOF apogee, whatever the reduction method."""
    rows = run_case(name)
    for start in START_LABELS:
        for method in METHODS:
            r = _pick(rows, start, method, "planar 3DOF")
            assert abs(r["e_h"]) <= 1e-6 * r["h_true"], (name, start, method, r["e_h"])


@pytest.mark.parametrize("name", UNIFORM)
def test_in_a_uniform_wind_the_air_relative_plane_is_the_3d_point_mass(name: str) -> None:
    """§6.5: point mass + uniform wind: air-relative reproduces the 3D point-mass apogee to
    integrator tolerance (after burnout, where the planar run and R5 have the same forces)."""
    rows = run_case(name)
    for start in AFTER_BURNOUT:
        r = _pick(rows, start, "air-relative", "planar point mass")
        assert (
            abs(r["e_h"] - _pick(rows, start, "-", "3D point mass (R5)")["e_h"])
            < 1e-6 * r["h_true"]
        )
    # and the other planes do not, where the wind has a part across the ground-velocity plane
    case = CASE_BY_NAME[name]
    if case.wind["params"]["direction_from_deg"] in (0.0, 180.0) and case.tilt_deg > 0.0:
        r = _pick(rows, "burnout", "ground-velocity", "planar point mass")
        r5 = _pick(rows, "burnout", "-", "3D point mass (R5)")
        air = _pick(rows, "burnout", "air-relative", "planar point mass")
        assert abs(r["e_h"] - r5["e_h"]) > abs(air["e_h"] - r5["e_h"]) + 1e-3


@pytest.mark.parametrize("name", SHEAR)
def test_under_shear_the_air_relative_point_mass_error_is_inside_the_eps_d_bound(name: str) -> None:
    """§6.5: R3's error under shear stays below `eps_D` times the drag share of the deceleration
    (here: the height the drag takes off the vacuum apogee), after burnout."""
    rows = run_case(name)
    for start in AFTER_BURNOUT:
        r = _pick(rows, start, "air-relative", "planar point mass")
        error = abs(r["e_h"] - _pick(rows, start, "-", "3D point mass (R5)")["e_h"])
        assert error <= r["eps_D"] * r["drag_loss"] + 1e-6, (name, start, error, r["eps_D"])


def test_an_unreduced_restart_reproduces_the_truth_so_the_reduction_error_is_the_difference() -> (
    None
):
    """(d) of §6.5, the 6DOF predictor from the unreduced state, is the truth itself (the
    restart test of DE-R1 shows it to 1e-9): `e_reduction = (a) - (d)` is the `e_h` of the
    planar 3DOF."""
    scenario = Scenario.validate(_rocket_data("6dof", _uniform(5.0, 0.0), 5.0))
    registry = _registry()
    models = resolve_scenario_models(scenario, registry)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        truth = run_flight_from_scenario(scenario, registry, flight_duration_s=DURATION)
    dyn = dynamics_from_scenario(scenario, models)
    t = truth.trajectory.t
    k = int(np.searchsorted(t, BURN_TIME))
    again = _fly(
        models, truth.trajectory.frame, truth.trajectory.y[:, k, :], t[k:], dyn, models.air_velocity
    )
    assert _apogee_point(again)[0] == pytest.approx(_apogee_point(truth)[0], rel=1e-9)


# -- the report ----------------------------------------------------------------------------

_COLUMNS = (
    "case", "group", "start", "t_r", "method", "predictor", "e_h", "e_t", "e_xy",
    "h_true", "h_pred", "crosswind", "v_ground_across", "v_air_across", "sideslip_deg",
    "airspeed", "airspeed_planar",
    "eps_D", "drag_loss", "h_r5", "fallback",
)  # fmt: skip


def _markdown(rows: list[Row]) -> str:
    out = ["# Reduction error study (generated by tests/validation/test_reduction.py)", ""]
    out.append(
        "e_h: apogee error (m), e_t: apogee time error (s), "
        "e_xy: horizontal apogee position error (m)."
    )
    for case in CASES:
        out += [
            "",
            f"## {case.name}  (tilt {case.tilt_deg:g} deg, "
            f"wind: {case.wind.get('params', 'none')})",
            "",
        ]
        out += [
            "| start | t_r | predictor | method | e_h | e_t | e_xy |",
            "|---|---|---|---|---|---|---|",
        ]
        for r in (r for r in rows if r["case"] == case.name):
            out.append(
                f"| {r['start']} | {r['t_r']} | {r['predictor']} | {r['method']} | "
                f"{r['e_h']:+.3f} | {r['e_t']:+.3f} | {r['e_xy']:.2f} |"
            )
    return "\n".join(out) + "\n"


def test_the_study_is_written_to_temporary(study_output_dir: Path) -> None:
    rows = _all_rows()
    assert len(rows) == len(CASES) * len(START_LABELS) * 7
    with (study_output_dir / "reduction_study.csv").open(
        "w", newline="", encoding="utf-8"
    ) as handle:
        writer = csv.DictWriter(handle, fieldnames=_COLUMNS, extrasaction="ignore", restval="")
        writer.writeheader()
        writer.writerows(rows)
    (study_output_dir / "reduction_study.md").write_text(_markdown(rows), encoding="utf-8")
