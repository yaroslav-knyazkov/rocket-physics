"""`models/aerodynamics/openrocket/buildup.py` (RP-028, architecture §7.1, §7.8, §12.4):
(3.97) assembly into a per-term `DragBreakdown`.

Class-D self-consistency tests: total equals the sum of its own terms, every term is
non-negative, `base_step` is zero on a clean geometry, the burning switch only moves `base`,
every term really is rescaled by `1/S_ref`, and the new normal-force build-up collapses to the
old `barrowman_coefficients` helper at Ma -> 0.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from tolerances import ANALYTIC, CROSSCHECK_OPENROCKET

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.barrowman import barrowman_coefficients
from rocket_physics.models.aerodynamics.openrocket.buildup import DragBreakdown, drag_buildup
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference
from rocket_physics.models.aerodynamics.openrocket.normal_force import normal_force_coefficients
from rocket_physics.models.aerodynamics.openrocket.nose_wave import nose_pressure_cd

MACH = np.array([0.1, 0.3, 0.6, 0.9, 1.0, 1.1, 1.5, 2.0, 3.0])
_TERMS = (
    "friction",
    "nose_pressure",
    "transition_pressure",
    "base",
    "base_step",
    "fin_pressure",
    "parasitic",
)


def _fins() -> dict:
    return {
        "count": 3,
        "root_chord": 0.10,
        "tip_chord": 0.10,
        "semispan": 0.08,
        "sweep_length": 0.0577,
        "thickness": 0.0025,
        "profile": "square",
        "station": 1.2,
    }


def _clean_geometry() -> VehicleGeometry:
    return VehicleGeometry.model_validate(
        {
            "nose": {
                "length": 0.30,
                "base_diameter": 0.08,
                "shape": "haack",
                "shape_parameter": 0.0,
            },
            "forward_tube": {"length": 1.3221, "diameter": 0.08},
            "fins": _fins(),
            "launch_lug": {"count": 2, "outer_diameter": 0.010, "length": 0.010},
        }
    )


def _stepped_geometry() -> VehicleGeometry:
    # Boattail, then a tube, then a tail cone whose fore diameter (0.0572) is narrower than the
    # tube (0.059): a legal rearward step, so `base_step` is non-zero.
    return VehicleGeometry.model_validate(
        {
            "nose": {
                "length": 0.30,
                "base_diameter": 0.08,
                "shape": "haack",
                "shape_parameter": 0.0,
            },
            "forward_tube": {"length": 0.85, "diameter": 0.08},
            # Short enough that gamma < 3, so the boattail pressure term is non-zero.
            "mid_transition": {"length": 0.03, "fore_diameter": 0.08, "aft_diameter": 0.059},
            "aft_tube": {"length": 0.336, "diameter": 0.059},
            "tail_transition": {
                "length": 0.0361,
                "fore_diameter": 0.0572,
                "aft_diameter": 0.0483,
            },
            "fins": _fins(),
            "launch_lug": {"count": 2, "outer_diameter": 0.010, "length": 0.010},
        }
    )


def _flare_geometry() -> VehicleGeometry:
    return VehicleGeometry.model_validate(
        {
            "nose": {
                "length": 0.30,
                "base_diameter": 0.08,
                "shape": "haack",
                "shape_parameter": 0.0,
            },
            "forward_tube": {"length": 0.85, "diameter": 0.08},
            "mid_transition": {"length": 0.10, "fore_diameter": 0.08, "aft_diameter": 0.103},
            "aft_tube": {"length": 0.336, "diameter": 0.103},
            "fins": _fins(),
            "launch_lug": {"count": 2, "outer_diameter": 0.010, "length": 0.010},
        }
    )


def _flow(geometry: VehicleGeometry) -> FlowReference:
    # Sea-level-ish air; fixed numbers so the tests do not depend on an atmosphere adapter.
    return FlowReference.explicit(
        density=1.1,
        speed_of_sound=340.0,
        dynamic_viscosity=1.8e-5,
        reference_length=geometry.total_length,
    )


def _terms(breakdown: DragBreakdown) -> dict[str, np.ndarray]:
    return {name: getattr(breakdown, name) for name in _TERMS}


# -- (3.97): total is the sum --------------------------------------------------------------------


@pytest.mark.parametrize("make", [_clean_geometry, _stepped_geometry, _flare_geometry])
def test_total_equals_the_sum_of_its_own_terms(make) -> None:
    geometry = make()
    breakdown = drag_buildup(geometry, _flow(geometry), MACH)

    expected = sum(_terms(breakdown).values())
    np.testing.assert_allclose(breakdown.total, expected, rtol=ANALYTIC.rtol)


def test_breakdown_carries_the_mach_grid_and_one_value_per_mach() -> None:
    geometry = _clean_geometry()
    breakdown = drag_buildup(geometry, _flow(geometry), MACH)

    np.testing.assert_array_equal(breakdown.mach, MACH)
    for term in _terms(breakdown).values():
        assert term.shape == MACH.shape


@pytest.mark.parametrize("make", [_clean_geometry, _stepped_geometry, _flare_geometry])
def test_every_term_is_non_negative_over_the_mach_grid(make) -> None:
    geometry = make()
    breakdown = drag_buildup(geometry, _flow(geometry), MACH)

    for name, term in _terms(breakdown).items():
        assert np.all(term >= 0.0), name


def test_base_step_is_zero_on_a_geometry_without_a_diameter_step() -> None:
    geometry = _clean_geometry()
    breakdown = drag_buildup(geometry, _flow(geometry), MACH)

    assert np.all(breakdown.base_step == 0.0)


def test_base_step_is_charged_when_a_tail_cone_steps_down_from_its_tube() -> None:
    geometry = _stepped_geometry()
    breakdown = drag_buildup(geometry, _flow(geometry), MACH)

    assert np.all(breakdown.base_step > 0.0)


def test_a_vehicle_without_a_launch_lug_has_zero_parasitic_drag() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.30, "base_diameter": 0.08, "shape": "conical"},
            "forward_tube": {"length": 1.0, "diameter": 0.08},
            "fins": _fins(),
        }
    )
    breakdown = drag_buildup(geometry, _flow(geometry), MACH)

    assert np.all(breakdown.parasitic == 0.0)


def test_a_vehicle_without_transitions_has_zero_transition_pressure() -> None:
    geometry = _clean_geometry()
    breakdown = drag_buildup(geometry, _flow(geometry), MACH)

    assert np.all(breakdown.transition_pressure == 0.0)


def test_transition_pressure_is_the_sum_over_both_transitions() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.30, "base_diameter": 0.08, "shape": "conical"},
            "forward_tube": {"length": 0.5, "diameter": 0.08},
            "mid_transition": {"length": 0.04, "fore_diameter": 0.08, "aft_diameter": 0.06},
            "aft_tube": {"length": 0.3, "diameter": 0.06},
            "tail_transition": {"length": 0.03, "fore_diameter": 0.06, "aft_diameter": 0.04},
            "fins": {**_fins(), "station": 1.0},
        }
    )
    only_mid = geometry.model_copy(update={"tail_transition": None})
    breakdown = drag_buildup(geometry, _flow(geometry), MACH)
    breakdown_mid = drag_buildup(only_mid, _flow(only_mid), MACH)

    assert np.all(breakdown.transition_pressure > breakdown_mid.transition_pressure)


# -- burning switch (§7.6) -----------------------------------------------------------------------


def test_burning_reduces_only_the_base_term_by_the_motor_exit_area() -> None:
    geometry = _clean_geometry()
    flow = _flow(geometry)
    exit_area = 0.25 * geometry.reference_area

    coasting = drag_buildup(geometry, flow, MACH)
    burning = drag_buildup(geometry, flow, MACH, burning=True, motor_exit_area=exit_area)

    np.testing.assert_allclose(burning.base, coasting.base * 0.75, rtol=ANALYTIC.rtol)
    for name in _TERMS:
        if name != "base":
            np.testing.assert_array_equal(getattr(burning, name), getattr(coasting, name))
    assert np.all(burning.total < coasting.total)


def test_burning_without_a_motor_exit_area_is_rejected() -> None:
    geometry = _clean_geometry()
    with pytest.raises(ModelError, match="motor_exit_area"):
        drag_buildup(geometry, _flow(geometry), MACH, burning=True)


def test_coasting_ignores_a_supplied_motor_exit_area() -> None:
    geometry = _clean_geometry()
    flow = _flow(geometry)

    with_area = drag_buildup(geometry, flow, MACH, motor_exit_area=0.001)
    without = drag_buildup(geometry, flow, MACH)

    np.testing.assert_array_equal(with_area.base, without.base)


# -- reference-area scaling (§12.4 `S_ref` independence) -----------------------------------------


class _DoubleAreaGeometry(VehicleGeometry):
    """Same vehicle, but reports twice the reference area: every term is `A_component / S_ref`,
    so every term must halve exactly, and no term may keep a stale `S_ref` of its own."""

    @property
    def reference_area(self) -> float:
        return 2.0 * super().reference_area


@pytest.mark.parametrize("make", [_stepped_geometry, _flare_geometry])
def test_doubling_the_reference_area_halves_every_term(make) -> None:
    base = make()
    doubled = _DoubleAreaGeometry.model_validate(base.model_dump())
    flow = _flow(base)

    reference = drag_buildup(base, flow, MACH)
    scaled = drag_buildup(doubled, flow, MACH)

    for name in _TERMS:
        np.testing.assert_allclose(
            getattr(scaled, name), 0.5 * getattr(reference, name), rtol=ANALYTIC.rtol, err_msg=name
        )


def test_every_term_is_non_zero_on_the_stepped_vehicle_so_the_scaling_test_has_teeth() -> None:
    geometry = _stepped_geometry()
    breakdown = drag_buildup(geometry, _flow(geometry), MACH)

    for name, term in _terms(breakdown).items():
        assert np.any(term > 0.0), name


def test_nose_term_is_rescaled_from_the_nose_area_to_the_reference_area() -> None:
    # Flare vehicle: nose base 0.08 m, reference diameter 0.103 m (the aft tube).
    geometry = _flare_geometry()
    nose = geometry.nose
    raw = nose_pressure_cd(
        nose.shape,
        nose.shape_parameter,
        geometry.nose_fineness_ratio,
        nose.joint_angle_deg,
        MACH,
    )

    breakdown = drag_buildup(geometry, _flow(geometry), MACH)

    ratio = (0.08 / 0.103) ** 2  # 0.60326; the ticket's quoted 0.60307 is a rounding slip
    assert ratio == pytest.approx(0.603261, abs=1e-6)
    np.testing.assert_allclose(breakdown.nose_pressure, raw * ratio, rtol=ANALYTIC.rtol)


# -- plausibility of the whole curve -------------------------------------------------------------


def test_total_drag_has_a_plausible_subsonic_level_and_a_transonic_rise() -> None:
    geometry = _clean_geometry()
    breakdown = drag_buildup(geometry, _flow(geometry), np.array([0.3, 0.9, 1.1, 2.0]))
    cd_03, cd_09, cd_11, cd_20 = breakdown.total

    assert 0.2 < cd_03 < 0.8
    assert cd_11 > cd_09 > cd_03  # transonic rise
    assert cd_20 < cd_11  # wave drag falls again at supersonic speed


def test_powered_drag_is_below_coasting_drag_across_the_grid() -> None:
    geometry = _clean_geometry()
    flow = _flow(geometry)
    exit_area = 0.3 * geometry.reference_area

    off = drag_buildup(geometry, flow, MACH)
    on = drag_buildup(geometry, flow, MACH, burning=True, motor_exit_area=exit_area)

    assert np.all(on.total < off.total)


# -- link to the old lift helper -----------------------------------------------------------------


def test_normal_force_at_mach_zero_reproduces_the_barrowman_helper() -> None:
    # Conical nose whose base is the reference diameter, plain tube, one fin set: the case
    # `barrowman_coefficients` models.
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.30, "base_diameter": 0.08, "shape": "conical"},
            "forward_tube": {"length": 1.0, "diameter": 0.08},
            "fins": {
                "count": 3,
                "root_chord": 0.12,
                "tip_chord": 0.06,
                "semispan": 0.09,
                "sweep_length": 0.05,
                "thickness": 0.003,
                "profile": "square",
                "station": 1.0,
            },
        }
    )
    fins = geometry.fins
    # Barrowman's `l_m` is the length of the midchord line, root to tip -- the hypotenuse of the
    # semispan and the midchord sweep distance.
    midchord_sweep = fins.sweep_length + (fins.tip_chord - fins.root_chord) / 2.0
    midchord_line = math.hypot(fins.semispan, midchord_sweep)
    # Classical Barrowman fin CP, measured from the root leading edge.
    cr, ct, xm = fins.root_chord, fins.tip_chord, fins.sweep_length
    fin_cp_from_root_le = (
        xm / 3.0 * (cr + 2.0 * ct) / (cr + ct) + (cr + ct - cr * ct / (cr + ct)) / 6.0
    )

    expected = barrowman_coefficients(
        {
            "nose_length": 0.30,
            "reference_diameter": geometry.reference_diameter,
            "fin_count": fins.count,
            "fin_semispan": fins.semispan,
            "fin_root_chord": cr,
            "fin_tip_chord": ct,
            "fin_midchord_sweep_length": midchord_line,
            "fin_root_radius": geometry.reference_diameter / 2.0,
            "fin_station": fins.station + fin_cp_from_root_le,
        }
    )
    result = normal_force_coefficients(geometry, np.array([0.0]))

    assert result.c_z_alpha[0] == pytest.approx(
        expected["c_z_alpha"], rel=CROSSCHECK_OPENROCKET.rtol
    )
    assert result.x_cp[0] == pytest.approx(expected["x_cp"], rel=CROSSCHECK_OPENROCKET.rtol)
    assert math.isfinite(result.x_cp[0])
