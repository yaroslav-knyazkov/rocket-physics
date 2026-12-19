"""`models/aerodynamics/openrocket/friction.py` (RP-021, OpenRocket-aerodynamics stage, §7.2):
skin friction, (3.78)-(3.85) of `openrocket-aero-proposal.md`'s thesis numbering.

Two seams under test:

- `skin_friction_coefficient(reynolds, mach, roughness, length)` -- the pure base-coefficient +
  compressibility-correction formula (3.78)-(3.84), independent of any `VehicleGeometry`. Its
  tests pin the three resolved decisions (architecture §7.2): no transonic blend (hard switch at
  `Ma=1`), the roughness-limited floor rule, and `R_crit` evaluated once per call.
- `friction_cd(geometry, flow, mach)` -- the (3.85) conversion to `S_ref`, exercised against a
  small hand-built `VehicleGeometry` + `FlowReference.explicit` fixture.

Every expected value below is a standalone transcription of the thesis equations (independent of
`friction.py`'s own code), the same convention `test_openrocket_flow.py` uses for its own
hand-computed literals.
"""

from __future__ import annotations

import warnings

import numpy as np
import pytest

from rocket_physics.config.geometry import BodyTube, FinSet, NoseCone, VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference
from rocket_physics.models.aerodynamics.openrocket.friction import (
    friction_cd,
    skin_friction_coefficient,
)

# -- skin_friction_coefficient: no transonic blend (decision 1) -------------------------------


def test_subsonic_and_supersonic_branches_differ_at_mach_09_and_13() -> None:
    # Re = 1e6 fixed, roughness/length = 20e-6 -> R_crit ~= 3.89e6, so Re stays in the
    # smooth-turbulent regime across this whole batch; only the compressibility branch changes.
    # cf_turb_base = 1/(1.5*ln(1e6)-5.6)^2 = 0.004372288669946027, a standalone calculation of
    # (3.78).
    reynolds = np.array([1.0e6, 1.0e6])
    mach = np.array([0.9, 1.3])
    expected = [0.004018133287680399, 0.003835276781537061]
    result = skin_friction_coefficient(reynolds, mach, roughness=20e-6, length=1.0)
    np.testing.assert_allclose(result, expected, rtol=1e-12)


def test_mach_one_matches_the_pure_subsonic_formula_not_a_blend() -> None:
    # Same Re=1e6 fixture as above. The pure subsonic (3.82) value at Ma=1.0 is
    # 0.003935059802951424. A 50/50 linear blend of (3.82) and (3.83) at Ma=1.0 (the MATLAB's own
    # `ormach_blend` midpoint) would instead give 0.003983453572656037 -- a different number. The
    # switch must land on the first value, proving no blending is applied at the boundary.
    reynolds = np.array([1.0e6])
    mach = np.array([1.0])
    result = skin_friction_coefficient(reynolds, mach, roughness=20e-6, length=1.0)
    blended_value = 0.003983453572656037
    pure_subsonic_value = 0.003935059802951424
    np.testing.assert_allclose(result, [pure_subsonic_value], rtol=1e-12)
    assert not np.isclose(result[0], blended_value, rtol=1e-9)


def test_mach_just_above_one_uses_the_supersonic_formula_exactly() -> None:
    # Ma=1.0 + 1e-9 must already be on the pure supersonic (3.83) branch -- confirms the switch is
    # a hard boundary, not a 0.9-1.1 blend window.
    reynolds = np.array([1.0e6])
    mach = np.array([1.0 + 1e-9])
    result = skin_friction_coefficient(reynolds, mach, roughness=20e-6, length=1.0)
    pure_supersonic_value_at_1 = 0.004031847342360649
    np.testing.assert_allclose(result, [pure_supersonic_value_at_1], rtol=1e-6)


# -- R_crit crossing (decision 3): evaluated once, compared per Mach --------------------------


def test_reynolds_below_and_above_r_crit_select_different_regimes() -> None:
    # roughness=20e-6, length=1.0 -> R_crit = 51*(20e-6)^-1.039 ~= 3,888,660.3. Re=1e6 is below
    # (smooth-turbulent regime); Re=1e7 is above (roughness-limited regime). Mach=0.5 for both, so
    # only the regime switch -- not the compressibility branch -- is under test.
    reynolds = np.array([1.0e6, 1.0e7])
    mach = np.array([0.5, 0.5])
    expected = [0.004262981453197376, 0.003583938867590749]
    result = skin_friction_coefficient(reynolds, mach, roughness=20e-6, length=1.0)
    np.testing.assert_allclose(result, expected, rtol=1e-9)


# -- the roughness-limited floor rule (decision 2) ---------------------------------------------


def test_roughness_limited_value_is_floored_at_the_turbulent_value() -> None:
    # roughness=20e-6, length=1.0 -> R_crit ~= 3,888,660.3; Re = 1.5*R_crit ~= 5,832,990.5 is
    # above R_crit (roughness-limited regime selected), but at Ma=2.0 the raw (3.84)-corrected
    # roughness value (0.0021371...) falls below the (3.83)-corrected turbulent value
    # (0.0024116...) -- a standalone calculation of both branches. The floor rule must return the
    # turbulent value instead of the smaller raw roughness one.
    r_crit = 51.0 * (20e-6) ** (-1.039)
    reynolds = np.array([1.5 * r_crit])
    mach = np.array([2.0])
    turbulent_value = 0.002411603558678683
    raw_roughness_value = 0.002137113218599135
    assert raw_roughness_value < turbulent_value
    result = skin_friction_coefficient(reynolds, mach, roughness=20e-6, length=1.0)
    np.testing.assert_allclose(result, [turbulent_value], rtol=1e-9)


def test_floor_does_not_apply_when_roughness_value_already_exceeds_turbulent() -> None:
    # Same R_crit crossing as test_reynolds_below_and_above_r_crit_select_different_regimes, but
    # at the subsonic Ma=0.5 the raw roughness value naturally exceeds the turbulent one, so the
    # floor must be a no-op here (contrast with the Ma=2.0 case above).
    reynolds = np.array([1.0e7])
    mach = np.array([0.5])
    result = skin_friction_coefficient(reynolds, mach, roughness=20e-6, length=1.0)
    np.testing.assert_allclose(result, [0.003583938867590749], rtol=1e-9)


# -- a standalone hand-computed value, low-Re floor regime (3.81) ------------------------------


def test_mach_zero_does_not_raise_a_runtime_warning() -> None:
    # Static/on-the-rail Mach=0 is an ordinary input, and Reynolds=0 follows from it
    # (FlowReference.reynolds(0.0) = 0.0) -- it must select the (3.81) low-Re floor (Re=0 < 1e4)
    # without numpy ever evaluating log(0) for real and raising a "divide by zero encountered in
    # log" RuntimeWarning (np.where evaluates both branches eagerly).
    reynolds = np.array([0.0])
    mach = np.array([0.0])
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        result = skin_friction_coefficient(reynolds, mach, roughness=20e-6, length=1.0)
    np.testing.assert_allclose(result, [0.0148], rtol=1e-12)


def test_hand_computed_value_in_the_low_reynolds_floor_regime() -> None:
    # roughness=5e-6 ("optimum paint-spray", Table 3.2), length=0.5 -> R_crit ~= 7.99e6, far above
    # Re=5000 so Re<1e4 selects the (3.81) low-Re floor C_f=1.48e-2 rather than the (3.78) log
    # formula. Compressibility: Ma=0.3 subsonic -> (3.82) 1-0.1*0.3^2 = 0.991.
    # C_fc = 0.0148 * 0.991 = 0.0146668.
    reynolds = np.array([5000.0])
    mach = np.array([0.3])
    result = skin_friction_coefficient(reynolds, mach, roughness=5e-6, length=0.5)
    np.testing.assert_allclose(result, [0.0146668], rtol=1e-12)


# -- friction_cd: the (3.85) conversion to S_ref -----------------------------------------------


def _build_geometry() -> VehicleGeometry:
    return VehicleGeometry(
        nose=NoseCone(length=0.1, base_diameter=0.1, shape="conical"),
        forward_tube=BodyTube(length=0.9, diameter=0.1),
        fins=FinSet(
            count=3,
            root_chord=0.12,
            tip_chord=0.06,
            semispan=0.05,
            sweep_length=0.03,
            thickness=0.003,
            profile="square",
            station=0.8,
        ),
    )


def test_friction_cd_matches_a_hand_computed_3_85_conversion() -> None:
    # total_length=1.0, reference_area=0.007853981633974483, fineness_ratio=10.0,
    # wetted_area_body=0.3003053756506832, wetted_area_fins=0.027, mean_aerodynamic_chord=0.09,
    # fins.thickness=0.003, surface_roughness_m=20e-6 (default, Table 3.2 "aircraft
    # mass-production paint") -- every one of these is an already-tested VehicleGeometry property
    # (RP-017/RP-018), used here as a known-good input, not re-derived.
    #
    # density=1.2, a=340.0, mu=1.8e-5, reference_length=total_length=1.0 -> Re(Ma=0.6) =
    # 1.2*(0.6*340)*1.0/1.8e-5 = 13,599,999.999999998, above R_crit~=3,888,660.3 -> roughness-
    # limited regime; Ma=0.6 is subsonic, so both branches use (3.82), and the raw roughness
    # value already exceeds the turbulent value, so the floor is a no-op here.
    # C_fc = 0.0035435046854948534.
    #
    # (3.85): C_fric = C_fc * [(1+1/(2*10.0))*0.3003053756506832
    #                          + (1+2*0.003/0.09)*0.027] / 0.007853981633974483
    #                = 0.15525795357730474
    geometry = _build_geometry()
    flow = FlowReference.explicit(
        density=1.2, speed_of_sound=340.0, dynamic_viscosity=1.8e-5, reference_length=1.0
    )
    mach = np.array([0.6])
    result = friction_cd(geometry, flow, mach)
    np.testing.assert_allclose(result, [0.15525795357730474], rtol=1e-9)


def test_friction_cd_is_vectorized_over_mach() -> None:
    geometry = _build_geometry()
    flow = FlowReference.explicit(
        density=1.2, speed_of_sound=340.0, dynamic_viscosity=1.8e-5, reference_length=1.0
    )
    mach = np.array([0.3, 0.6, 0.9, 1.3, 2.0])
    result = friction_cd(geometry, flow, mach)
    assert result.shape == mach.shape
    assert np.all(np.isfinite(result))


def test_friction_cd_rejects_a_flow_reference_length_that_disagrees_with_geometry() -> None:
    # (3.79)/(3.80)'s roughness ratio R_s/L and flow.reynolds(mach)'s Re must share the same
    # thesis length scale L/Lt. geometry.total_length=1.0 here but flow was (mis)built with
    # reference_length=2.0 -- friction_cd must fail loudly (ModelError), not silently combine two
    # different length scales into a physically inconsistent C_fric.
    geometry = _build_geometry()
    mismatched_flow = FlowReference.explicit(
        density=1.2, speed_of_sound=340.0, dynamic_viscosity=1.8e-5, reference_length=2.0
    )
    with pytest.raises(ModelError):
        friction_cd(geometry, mismatched_flow, np.array([0.6]))


# -- S_ref referencing: friction is the one term (3.85) already does the rescale for ------------


def test_friction_cd_output_is_already_referenced_to_s_ref_not_wetted_area() -> None:
    # (3.85) builds in its own area ratio: C_fric = C_fc * [form-corrected wetted area] / A_ref.
    # Multiplying friction_cd's output back up by A_ref must reproduce exactly that bracketed
    # numerator (C_fc times the form-corrected wetted-area sum) -- i.e. friction_cd has already
    # divided by A_ref itself, unlike a per-component coefficient that a later module would still
    # need to rescale.
    geometry = _build_geometry()
    flow = FlowReference.explicit(
        density=1.2, speed_of_sound=340.0, dynamic_viscosity=1.8e-5, reference_length=1.0
    )
    mach = np.array([0.6])
    reynolds = flow.reynolds(mach)
    c_fc = skin_friction_coefficient(
        reynolds, mach, roughness=geometry.surface_roughness_m, length=geometry.total_length
    )
    form_corrected_wetted_area = (
        1.0 + 1.0 / (2.0 * geometry.fineness_ratio)
    ) * geometry.wetted_area_body + (
        1.0 + 2.0 * geometry.fins.thickness / geometry.mean_aerodynamic_chord
    ) * geometry.wetted_area_fins

    result = friction_cd(geometry, flow, mach)

    np.testing.assert_allclose(
        result * geometry.reference_area, c_fc * form_corrected_wetted_area, rtol=1e-12
    )
    # And the rescale is non-trivial: wetted area is a poor stand-in for reference area here, so
    # the raw C_fc and the S_ref-referenced output must differ substantially.
    assert not np.isclose(result[0], c_fc[0], rtol=0.5)


if __name__ == "__main__":
    pytest.main([__file__])
