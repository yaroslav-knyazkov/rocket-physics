"""Cross-check of the OpenRocket-style aerodynamics against the six oracle vehicles
(RP-031, architecture §12.3 and §12.5).

Everything numeric comes from `tests/data/openrocket_aero/`: the geometry from `vehicles.toml`,
and the Mach grid, flow reference, reference diameter, expected values and documented deviations
from `expected/<name>.json`. Nothing is hardcoded here, so replacing the oracle (MATLAB now, an
`.ork` export later) is a data-only change.

An oracle file with empty arrays means "not supplied yet": the test skips and says which file.
The expected values are never generated from this code.

The last section tests the comparison logic itself on small in-memory oracles. Those are not
goldens: they check that rescaling, term selection and `known_deltas` behave as documented.
"""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from tolerances import CROSSCHECK_OPENROCKET

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.models.aerodynamics.openrocket.buildup import drag_buildup
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference
from rocket_physics.models.aerodynamics.openrocket.normal_force import normal_force_coefficients

DRAG_VEHICLES = ("v1d", "v2d", "v3d")
LIFT_VEHICLES = ("v1l", "v2l", "v3l")
_DRAG_TERMS = (
    "friction",
    "nose_pressure",
    "transition_pressure",
    "base",
    "fin_pressure",
    "parasitic",
)

Oracle = dict[str, Any]
GeometryLoader = Callable[[str], VehicleGeometry]
OracleLoader = Callable[[str], tuple[Path, Oracle]]


# -- comparison logic ----------------------------------------------------------------------------


def oracle_supplied(oracle: Oracle) -> bool:
    """False while the oracle's numbers have not been produced (empty arrays)."""
    headline = oracle["total"] if oracle["kind"] == "drag" else oracle["c_z_alpha"]
    return len(oracle["mach"]) > 0 and len(headline) > 0


def _area_ratio(oracle: Oracle, geometry: VehicleGeometry) -> float:
    """Factor taking the oracle's coefficients to our reference area: they are referenced to
    `reference_diameter_m`, we use the vehicle's maximum body diameter."""
    return (oracle["reference_diameter_m"] / geometry.reference_diameter) ** 2


def _delta_rtols(oracle: Oracle) -> dict[str, float]:
    return {delta["term"]: delta["rtol"] for delta in oracle["known_deltas"]}


def _flow_for(oracle: Oracle, geometry: VehicleGeometry) -> FlowReference:
    flow = dict(oracle["flow"])
    if flow.get("reference_length") is None:
        flow["reference_length"] = geometry.total_length
    return FlowReference.explicit(**flow)


def _compare(name: str, ours: np.ndarray, expected: np.ndarray, rtol: float) -> list[str]:
    if np.allclose(ours, expected, rtol=rtol, atol=0.0):
        return []
    scale = np.where(expected == 0.0, 1.0, np.abs(expected))  # zero terms: report absolute
    worst = float(np.max(np.abs(ours - expected) / scale))
    return [f"{name}: worst relative difference {worst:.3g} exceeds rtol {rtol:.3g}"]


def drag_mismatches(geometry: VehicleGeometry, oracle: Oracle) -> list[str]:
    """Compare every supplied term and the total. Terms without an oracle entry are not compared;
    the total allows each documented delta its own `rtol` times our value of that term."""
    ratio = _area_ratio(oracle, geometry)
    mach = np.asarray(oracle["mach"], dtype=float)
    ours = drag_buildup(geometry, _flow_for(oracle, geometry), mach)
    delta_rtols = _delta_rtols(oracle)

    problems: list[str] = []
    for term in _DRAG_TERMS:
        expected = np.asarray(oracle["terms"][term], dtype=float)
        if expected.size == 0:
            continue
        rtol = delta_rtols.get(term, CROSSCHECK_OPENROCKET.rtol)
        problems += _compare(term, getattr(ours, term), expected * ratio, rtol)

    total_expected = np.asarray(oracle["total"], dtype=float) * ratio
    slack = sum(rtol * np.abs(getattr(ours, term)) for term, rtol in delta_rtols.items())
    base = CROSSCHECK_OPENROCKET.rtol * np.abs(total_expected)
    if not np.all(np.abs(ours.total - total_expected) <= base + slack):
        problems.append("total: outside the documented-deviation budget")
    return problems


def lift_mismatches(geometry: VehicleGeometry, oracle: Oracle) -> list[str]:
    """Compare the supplied per-component slopes and the total C_Z_alpha. `x_cp` has no oracle."""
    ratio = _area_ratio(oracle, geometry)
    mach = np.asarray(oracle["mach"], dtype=float)
    ours = normal_force_coefficients(geometry, mach)
    by_name = {component.name: component for component in ours.components}

    problems: list[str] = []
    for name, values in oracle["components"].items():
        expected = np.asarray(values, dtype=float)
        if expected.size == 0:
            continue
        problems += _compare(name, by_name[name].slope, expected * ratio, _lift_rtol(oracle, name))
    total_expected = np.asarray(oracle["c_z_alpha"], dtype=float) * ratio
    problems += _compare(
        "c_z_alpha", ours.c_z_alpha, total_expected, _lift_rtol(oracle, "c_z_alpha")
    )
    return problems


def _lift_rtol(oracle: Oracle, name: str) -> float:
    return _delta_rtols(oracle).get(name, CROSSCHECK_OPENROCKET.rtol)


# -- the six vehicles against their oracle files -------------------------------------------------


def _skip_if_not_supplied(path: Path, oracle: Oracle) -> None:
    if not oracle_supplied(oracle):
        pytest.skip(
            f"{path.name}: oracle numbers not supplied yet "
            f"(oracle={oracle['oracle']!r}, empty arrays)"
        )


@pytest.mark.parametrize("name", DRAG_VEHICLES)
def test_drag_build_up_matches_the_oracle(
    name: str, openrocket_aero_geometry: GeometryLoader, openrocket_aero_oracle: OracleLoader
) -> None:
    path, oracle = openrocket_aero_oracle(name)
    _skip_if_not_supplied(path, oracle)

    assert drag_mismatches(openrocket_aero_geometry(name), oracle) == []


@pytest.mark.parametrize("name", LIFT_VEHICLES)
def test_normal_force_slope_matches_the_oracle(
    name: str, openrocket_aero_geometry: GeometryLoader, openrocket_aero_oracle: OracleLoader
) -> None:
    path, oracle = openrocket_aero_oracle(name)
    _skip_if_not_supplied(path, oracle)

    assert lift_mismatches(openrocket_aero_geometry(name), oracle) == []


# -- fixture structure (no oracle numbers needed) ------------------------------------------------


@pytest.mark.parametrize(
    ("name", "kind", "caliber"),
    [
        ("v1d", "drag", 0.08),
        ("v2d", "drag", 0.08),
        ("v3d", "drag", 0.103),
        ("v1l", "lift", 0.08),
        ("v2l", "lift", 0.08),
        ("v3l", "lift", 0.103),
    ],
)
def test_fixture_geometry_loads_with_the_documented_caliber(
    name: str,
    kind: str,
    caliber: float,
    openrocket_aero_geometry: GeometryLoader,
    openrocket_aero_oracle: OracleLoader,
) -> None:
    geometry = openrocket_aero_geometry(name)
    _, oracle = openrocket_aero_oracle(name)

    assert geometry.reference_diameter == pytest.approx(caliber)
    assert oracle["vehicle"] == name
    assert oracle["kind"] == kind


def test_v3d_oracle_is_referenced_to_a_different_area_than_our_geometry(
    openrocket_aero_geometry: GeometryLoader, openrocket_aero_oracle: OracleLoader
) -> None:
    geometry = openrocket_aero_geometry("v3d")
    _, oracle = openrocket_aero_oracle("v3d")

    assert oracle["reference_diameter_m"] == pytest.approx(0.08)
    assert _area_ratio(oracle, geometry) == pytest.approx((0.08 / 0.103) ** 2)


def test_v2d_has_the_rearward_diameter_step_and_v1d_has_none(
    openrocket_aero_geometry: GeometryLoader,
) -> None:
    mach = np.array([0.5])
    for name, has_step in (("v1d", False), ("v2d", True)):
        geometry = openrocket_aero_geometry(name)
        flow = FlowReference.explicit(
            density=1.1,
            speed_of_sound=340.0,
            dynamic_viscosity=1.8e-5,
            reference_length=geometry.total_length,
        )
        step = drag_buildup(geometry, flow, mach).base_step[0]
        assert bool(step > 0.0) is has_step


def test_the_swapped_drag_filenames_are_recorded_in_the_oracle_notes(
    openrocket_aero_oracle: OracleLoader,
) -> None:
    _, v2d = openrocket_aero_oracle("v2d")
    _, v3d = openrocket_aero_oracle("v3d")

    assert "backwards" in v2d["oracle_notes"]
    assert "backwards" in v3d["oracle_notes"]


def test_every_oracle_file_currently_waits_for_its_numbers(
    openrocket_aero_oracle: OracleLoader,
) -> None:
    # Documents the present state; delete this test when the first oracle is supplied.
    for name in DRAG_VEHICLES + LIFT_VEHICLES:
        _, oracle = openrocket_aero_oracle(name)
        assert not oracle_supplied(oracle), name


# -- the comparison logic itself (in-memory oracles, not goldens) --------------------------------

_PLUMBING_FLOW = {
    "density": 1.1,
    "speed_of_sound": 340.0,
    "dynamic_viscosity": 1.8e-5,
    "reference_length": None,
}
_PLUMBING_MACH = [0.3, 0.9, 1.5]


def _plumbing_oracle(
    geometry: VehicleGeometry, *, oracle_diameter: float, known_deltas: list[dict]
) -> Oracle:
    """An oracle that agrees with our build-up by construction, written in the oracle's own
    reference area. Only for exercising `drag_mismatches`."""
    flow = FlowReference.explicit(**{**_PLUMBING_FLOW, "reference_length": geometry.total_length})
    ours = drag_buildup(geometry, flow, np.asarray(_PLUMBING_MACH))
    to_oracle = (geometry.reference_diameter / oracle_diameter) ** 2
    return {
        "kind": "drag",
        "oracle": "in-memory",
        "reference_diameter_m": oracle_diameter,
        "flow": dict(_PLUMBING_FLOW),
        "mach": list(_PLUMBING_MACH),
        "terms": {t: (getattr(ours, t) * to_oracle).tolist() for t in _DRAG_TERMS},
        "total": ((ours.total - ours.base_step) * to_oracle).tolist(),
        "known_deltas": known_deltas,
    }


_STEP_DELTA = {"term": "base_step", "rtol": 1.0, "reason": "no such term in the oracle"}


def test_comparison_accepts_an_oracle_in_a_different_reference_area(
    openrocket_aero_geometry: GeometryLoader,
) -> None:
    geometry = openrocket_aero_geometry("v3d")  # caliber 0.103
    oracle = _plumbing_oracle(geometry, oracle_diameter=0.08, known_deltas=[_STEP_DELTA])

    assert drag_mismatches(geometry, oracle) == []


def test_comparison_fails_if_the_reference_area_rescale_is_missing(
    openrocket_aero_geometry: GeometryLoader,
) -> None:
    geometry = openrocket_aero_geometry("v3d")
    oracle = _plumbing_oracle(geometry, oracle_diameter=0.08, known_deltas=[_STEP_DELTA])
    oracle["reference_diameter_m"] = geometry.reference_diameter  # pretend no rescale is needed

    assert drag_mismatches(geometry, oracle) != []


def test_comparison_flags_a_wrong_term(openrocket_aero_geometry: GeometryLoader) -> None:
    geometry = openrocket_aero_geometry("v1d")
    oracle = _plumbing_oracle(geometry, oracle_diameter=0.08, known_deltas=[])
    oracle["terms"]["friction"] = [1.1 * value for value in oracle["terms"]["friction"]]

    problems = drag_mismatches(geometry, oracle)

    assert any(problem.startswith("friction") for problem in problems)


def test_a_documented_delta_loosens_only_its_own_term(
    openrocket_aero_geometry: GeometryLoader,
) -> None:
    geometry = openrocket_aero_geometry("v1d")
    parasitic = {"term": "parasitic", "rtol": 0.02, "reason": "area definition"}
    oracle = _plumbing_oracle(geometry, oracle_diameter=0.08, known_deltas=[parasitic])
    oracle["terms"]["parasitic"] = [1.015 * value for value in oracle["terms"]["parasitic"]]
    oracle["terms"]["base"] = [1.015 * value for value in oracle["terms"]["base"]]

    problems = drag_mismatches(geometry, oracle)

    flagged = {problem.split(":")[0] for problem in problems}
    assert "base" in flagged
    assert "parasitic" not in flagged


def test_an_oracle_with_a_different_source_needs_no_code_change(
    openrocket_aero_geometry: GeometryLoader,
) -> None:
    geometry = openrocket_aero_geometry("v1d")
    oracle = _plumbing_oracle(geometry, oracle_diameter=0.08, known_deltas=[])
    oracle["oracle"] = "openrocket-ork"

    assert drag_mismatches(geometry, oracle) == []
