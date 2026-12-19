"""`models/aerodynamics/openrocket/transitions.py` (RP-023, OpenRocket-aerodynamics stage, §7.4):
`transition_pressure_cd`'s shoulder/boattail dispatch.

Every hand-computed expected value below is an independent, standalone evaluation of the
governing equations (written out again in this file, not obtained by calling
`transitions.py`/`nose_wave.py`/`base.py`) -- the same convention
`test_openrocket_nose_wave.py`/`test_openrocket_base.py` use. The shoulder fixtures below are
deliberately built with `fineness = length / (aft_diameter - fore_diameter) == 3.0` so the same
independently-recomputed (3.86)/(3.87) conical fit `test_openrocket_nose_wave.py` already
exercises applies here unchanged -- only the frontal-area rescale differs for a transition.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from rocket_physics.config.geometry import Transition, VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket.transitions import transition_pressure_cd

# -- independent oracle for the shoulder route's conical curve (3.86)/(3.87)/(B.3)-(B.6) ---------

_ISA_SPECIFIC_HEAT_RATIO = 1.4  # thesis Table 3.2, air -- restated standalone, not imported.


def _beta(mach: float) -> float:
    return math.sqrt(abs(mach**2 - 1.0))


def _conical_closed_form(sin_eps: float, mach: float) -> float:
    return 2.1 * sin_eps**2 + 0.5 * sin_eps / _beta(mach)


def _conical_closed_form_derivative(sin_eps: float, mach: float) -> float:
    beta = _beta(mach)
    sign = 1.0 if mach < 1.0 else -1.0
    return 0.5 * sin_eps * sign * mach / beta**3


def _conical_subsonic_cd(fineness: float, joint_angle_deg: float, mach: float) -> float:
    """(3.86)/(3.87) subsonic branch, fit at Ma=0.8 against the generalized (B.4) closed form --
    independently re-derived here from the thesis equations, the same method
    `test_openrocket_nose_wave.py` used to produce its own literal hand-computed constants."""
    eps = math.atan(1.0 / (2.0 * fineness))
    sin_eps = math.sin(eps)
    cd_m1 = sin_eps
    deriv_m1 = (4.0 / (_ISA_SPECIFIC_HEAT_RATIO + 1.0)) * (1.0 - 0.5 * cd_m1)
    del deriv_m1  # not needed for the subsonic branch itself, kept for documentation parity
    cd_m0 = 0.8 * math.sin(math.radians(joint_angle_deg)) ** 2
    fit_value = _conical_closed_form(sin_eps, 0.8)
    fit_deriv = _conical_closed_form_derivative(sin_eps, 0.8)
    target = fit_value - cd_m0
    exponent = 0.8 * fit_deriv / target
    coefficient = target / (0.8**exponent)
    return coefficient * mach**exponent + cd_m0


def _minimal_geometry(reference_diameter: float) -> VehicleGeometry:
    """A `VehicleGeometry` whose only purpose is to provide a known `reference_area`
    (`pi/4 * reference_diameter**2`) -- the transition under test is passed separately, not as
    one of this geometry's own components, since `transition_pressure_cd` is a pure function of
    `(transition, geometry, mach)` (ticket's own signature requirement)."""
    return VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": reference_diameter, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": reference_diameter},
            "fins": {
                "count": 4,
                "root_chord": 0.1,
                "tip_chord": 0.05,
                "semispan": 0.08,
                "sweep_length": 0.04,
                "thickness": 0.004,
                "profile": "square",
                "station": 0.3,
            },
        }
    )


# -- shoulder route (aft_diameter > fore_diameter) -----------------------------------------------


def test_shoulder_conical_matches_a_hand_computed_value() -> None:
    # fore=0.06, aft=0.10 -> fineness = 0.04/(0.10-0.06)... wait: length/(aft-fore).
    # length=0.12, aft-fore=0.04 -> fineness=3.0, the Stoney calibration fineness.
    transition = Transition(length=0.12, fore_diameter=0.06, aft_diameter=0.10, shape="conical")
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.5])

    result, warning = transition_pressure_cd(transition, geometry, mach)

    cd_frontal = _conical_subsonic_cd(fineness=3.0, joint_angle_deg=0.0, mach=0.5)
    area = math.pi / 4.0 * (0.10**2 - 0.06**2)
    expected = cd_frontal * area / geometry.reference_area
    assert result[0] == pytest.approx(expected, rel=1e-9)
    assert warning is False


def test_shoulder_ogive_082_factor_applies_only_to_the_ogive_shape() -> None:
    # shape_parameter=0.5 -> ogive's own 0.72*(kappa-0.5)**2+0.82 factor collapses to exactly
    # 0.82 (B.8) -- the exact factor the MATLAB reference code misapplies to non-ogive shapes
    # (architecture §7.4 / proposal §4.2). Confirms a transition's own ogive route carries this
    # scaling and a conical transition with the same geometry does NOT.
    conical = Transition(length=0.12, fore_diameter=0.06, aft_diameter=0.10, shape="conical")
    ogive = Transition(
        length=0.12, fore_diameter=0.06, aft_diameter=0.10, shape="ogive", shape_parameter=0.5
    )
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.5])

    conical_result, _ = transition_pressure_cd(conical, geometry, mach)
    ogive_result, _ = transition_pressure_cd(ogive, geometry, mach)

    assert ogive_result[0] == pytest.approx(0.82 * conical_result[0], rel=1e-9)
    # And NOT equal without the factor -- guards against a future change silently dropping it.
    assert ogive_result[0] != pytest.approx(conical_result[0], rel=1e-6)


def test_shoulder_supersonic_mach_sets_the_warning_flag() -> None:
    transition = Transition(length=0.12, fore_diameter=0.06, aft_diameter=0.10, shape="conical")
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.5, 1.5])

    _, warning = transition_pressure_cd(transition, geometry, mach)

    assert warning is True


def test_shoulder_subsonic_mach_does_not_set_the_warning_flag() -> None:
    transition = Transition(length=0.12, fore_diameter=0.06, aft_diameter=0.10, shape="conical")
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.3, 0.8, 1.0])

    _, warning = transition_pressure_cd(transition, geometry, mach)

    assert warning is False


# -- boattail route (aft_diameter < fore_diameter) -----------------------------------------------


def _base_cd_component(mach: float) -> float:
    # (3.94), restated standalone -- not imported from base.py.
    if mach <= 1.0:
        return 0.12 + 0.13 * mach**2
    return 0.25 / mach


def test_boattail_f_gamma_is_one_below_gamma_one() -> None:
    # gamma=0.5: length = 0.5*(fore-aft) = 0.5*0.02 = 0.01.
    transition = Transition(length=0.01, fore_diameter=0.10, aft_diameter=0.08)
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.5])

    result, warning = transition_pressure_cd(transition, geometry, mach)

    area = math.pi / 4.0 * (0.10**2 - 0.08**2)
    expected = 1.0 * _base_cd_component(0.5) * area / geometry.reference_area
    assert result[0] == pytest.approx(expected, rel=1e-12)
    assert warning is False


def test_boattail_f_gamma_at_the_gamma_one_boundary() -> None:
    # gamma=1.0: length = 1.0*0.02 = 0.02. Both f(gamma) readings (gamma<1 -> 1, and
    # (3-gamma)/2 at gamma=1 -> 1) agree here, so this only confirms continuity, not which
    # branch "owns" the point -- that is confirmed properly at gamma=3 below.
    transition = Transition(length=0.02, fore_diameter=0.10, aft_diameter=0.08)
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.5])

    result, _ = transition_pressure_cd(transition, geometry, mach)

    area = math.pi / 4.0 * (0.10**2 - 0.08**2)
    expected = 1.0 * _base_cd_component(0.5) * area / geometry.reference_area
    assert result[0] == pytest.approx(expected, rel=1e-12)


def test_boattail_f_gamma_in_the_middle_branch() -> None:
    # gamma=2.0: length = 2.0*0.02 = 0.04. f(gamma) = (3-2)/2 = 0.5.
    transition = Transition(length=0.04, fore_diameter=0.10, aft_diameter=0.08)
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.5])

    result, _ = transition_pressure_cd(transition, geometry, mach)

    area = math.pi / 4.0 * (0.10**2 - 0.08**2)
    expected = 0.5 * _base_cd_component(0.5) * area / geometry.reference_area
    assert result[0] == pytest.approx(expected, rel=1e-12)


def test_boattail_whole_term_is_exactly_zero_at_the_gamma_three_boundary() -> None:
    # gamma=3.0: length = 3.0*0.02 = 0.06. f(gamma>=3) = 0 -- the ">=3" branch, not the open
    # "(3-gamma)/2" branch's own (coincidentally also 0) value, owns this boundary.
    transition = Transition(length=0.06, fore_diameter=0.10, aft_diameter=0.08)
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.5])

    result, warning = transition_pressure_cd(transition, geometry, mach)

    assert result[0] == 0.0
    assert warning is False


def test_boattail_whole_term_is_exactly_zero_above_gamma_three() -> None:
    # gamma=3.5: length = 3.5*0.02 = 0.07. The WHOLE term must be exactly 0.0, not just f(gamma)
    # -- i.e. the implementation must not, say, still multiply by a tiny nonzero leftover.
    transition = Transition(length=0.07, fore_diameter=0.10, aft_diameter=0.08)
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.3, 0.8, 1.5, 3.0])

    result, _ = transition_pressure_cd(transition, geometry, mach)

    assert np.all(result == 0.0)


def test_boattail_is_vectorized_over_a_mach_array() -> None:
    transition = Transition(length=0.04, fore_diameter=0.10, aft_diameter=0.08)
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.linspace(0.0, 3.0, 7)

    result, _ = transition_pressure_cd(transition, geometry, mach)

    assert result.shape == mach.shape


# -- dispatch (shoulder vs boattail), and the S_ref rescale convention ---------------------------


def test_dispatch_routes_a_shoulder_transition_to_the_nose_cone_formula() -> None:
    transition = Transition(length=0.12, fore_diameter=0.06, aft_diameter=0.10, shape="conical")
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.5])

    result, _ = transition_pressure_cd(transition, geometry, mach)

    cd_frontal = _conical_subsonic_cd(fineness=3.0, joint_angle_deg=0.0, mach=0.5)
    area = math.pi / 4.0 * (0.10**2 - 0.06**2)
    expected_shoulder = cd_frontal * area / geometry.reference_area
    assert result[0] == pytest.approx(expected_shoulder, rel=1e-9)
    # And NOT the boattail formula's value for the mirrored geometry -- would be a different
    # number entirely (uses base_cd_component/f(gamma), not the conical curve).
    gamma = 0.12 / 0.04
    f_gamma = 1.0 if gamma < 1.0 else ((3.0 - gamma) / 2.0 if gamma < 3.0 else 0.0)
    wrong_boattail_value = f_gamma * _base_cd_component(0.5) * area / geometry.reference_area
    assert result[0] != pytest.approx(wrong_boattail_value, rel=1e-6)


def test_dispatch_routes_a_boattail_transition_to_the_base_drag_formula() -> None:
    transition = Transition(length=0.04, fore_diameter=0.10, aft_diameter=0.08)
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.5])

    result, _ = transition_pressure_cd(transition, geometry, mach)

    area = math.pi / 4.0 * (0.10**2 - 0.08**2)
    expected_boattail = 0.5 * _base_cd_component(0.5) * area / geometry.reference_area
    assert result[0] == pytest.approx(expected_boattail, rel=1e-12)


def test_output_is_rescaled_to_the_geometrys_own_reference_area() -> None:
    # Doubling reference_diameter quarters reference_area (pi/4*d**2) and therefore the output
    # -- an independent confirmation that the S_ref rescale is actually applied, the same
    # "already-at-S_ref" convention friction_cd/base_cd's own test files check.
    transition = Transition(length=0.04, fore_diameter=0.10, aft_diameter=0.08)
    small_ref = _minimal_geometry(reference_diameter=0.2)
    large_ref = _minimal_geometry(reference_diameter=0.4)
    mach = np.array([0.5])

    small_result, _ = transition_pressure_cd(transition, small_ref, mach)
    large_result, _ = transition_pressure_cd(transition, large_ref, mach)

    assert large_result[0] == pytest.approx(small_result[0] / 4.0, rel=1e-9)


# -- degenerate geometry: fail loudly (ModelError), not with an unguarded ZeroDivisionError -----


def test_shoulder_with_zero_length_raises_model_error_instead_of_crashing() -> None:
    # Transition.length is `ge=0.0` (unlike NoseCone.length's `gt=0.0`), so a zero-length
    # shoulder is schema-legal -- fineness = 0.0/(aft-fore) = 0.0, and (B.3)'s
    # `atan(1/(2*fineness))` would otherwise divide by zero three calls deep inside
    # nose_wave.py's `_conical_pressure_cd` (code-review finding, RP-023).
    transition = Transition(length=0.0, fore_diameter=0.06, aft_diameter=0.10, shape="conical")
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.5])

    with pytest.raises(ModelError):
        transition_pressure_cd(transition, geometry, mach)


def test_degenerate_equal_diameter_transition_raises_model_error_instead_of_crashing() -> None:
    # fore_diameter == aft_diameter is schema-legal (neither Transition's own field validators
    # nor VehicleGeometry's continuity check forbid an exactly-equal pair) but is neither a
    # shoulder nor a boattail -- the dispatch's `aft_diameter > fore_diameter` test would
    # otherwise route it to the boattail branch, where `gamma = length / (fore - aft)` divides
    # by zero (code-review finding, RP-023).
    transition = Transition(length=0.05, fore_diameter=0.08, aft_diameter=0.08)
    geometry = _minimal_geometry(reference_diameter=0.2)
    mach = np.array([0.5])

    with pytest.raises(ModelError):
        transition_pressure_cd(transition, geometry, mach)
