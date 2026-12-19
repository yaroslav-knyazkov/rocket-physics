"""`models/aerodynamics/openrocket/base.py` (RP-025, OpenRocket-aerodynamics stage, §7.6):
base drag and inter-component annulus steps.

Two distinct public functions, both referenced to `reference_area` (`S_ref`) by construction:

- `base_cd_component(mach)` -- (3.94)'s bare per-Mach base-drag coefficient, imported sideways
  by RP-023's `transitions.py` for its own boattail term. Tested in isolation against the two
  Class-A values the ticket specifies, plus the `Ma=1.0` branch-agreement check.
- `base_cd(geometry, mach, *, motor_exit_area, reference_area)` -- the terminal base-drag term
  (half 1 of §7.6), against the full aft-most disk minus the motor's exit area.
- `base_step_cd(geometry, mach, *, reference_area)` -- the inter-component annulus-step term
  (half 2 of §7.6, D3 option A), summed over every legal rearward diameter step between
  consecutive body components. Identically zero on a geometry that passes RP-017's §4.3
  continuity rule.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from rocket_physics.config.geometry import BodyTube, FinSet, NoseCone, Transition, VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket.base import (
    base_cd,
    base_cd_component,
    base_step_cd,
)

# -- base_cd_component -----------------------------------------------------------------------


def test_base_cd_component_matches_the_class_a_value_at_mach_0_5() -> None:
    # 0.12 + 0.13*0.25 = 0.1525 -- the ticket's own exact Class-A oracle.
    result = base_cd_component(np.array([0.5]))
    assert result[0] == pytest.approx(0.1525, rel=1e-12)


def test_base_cd_component_matches_the_class_a_value_at_mach_2_0() -> None:
    # 0.25 / 2.0 = 0.125 -- the ticket's own exact Class-A oracle.
    result = base_cd_component(np.array([2.0]))
    assert result[0] == pytest.approx(0.125, rel=1e-12)


def test_base_cd_component_branches_agree_exactly_at_the_mach_one_boundary() -> None:
    # Subsonic branch owns Ma=1 (Ma<=1): 0.12+0.13 = 0.25. Supersonic branch at Ma=1: 0.25/1 =
    # 0.25. Unlike stagnation_cd's own Ma=1 kink, these two must agree exactly -- a disagreement
    # here means the formula was mistyped.
    at_boundary = base_cd_component(np.array([1.0]))[0]
    assert at_boundary == pytest.approx(0.25, rel=1e-12)
    just_above = base_cd_component(np.array([1.0 + 1e-9]))[0]
    assert just_above == pytest.approx(0.25, rel=1e-6)


def test_base_cd_component_is_vectorized_over_a_mach_array() -> None:
    mach = np.array([0.0, 0.5, 1.0, 2.0, 3.0])
    result = base_cd_component(mach)
    assert result.shape == mach.shape
    # Ma=0.0: 0.12 + 0 = 0.12 (subsonic branch; must not divide by zero via the discarded
    # supersonic branch -- np.where evaluates both eagerly).
    assert result[0] == pytest.approx(0.12, rel=1e-12)


def test_base_cd_component_does_not_raise_a_runtime_warning_at_mach_zero() -> None:
    # Regression guard: the supersonic branch (0.25/Ma) is discarded at Ma=0 by np.where, but
    # np.where evaluates both branches eagerly -- a naive implementation divides by zero here.
    with np.errstate(all="raise"):
        result = base_cd_component(np.array([0.0, 0.5, 1.0, 2.0]))
    assert np.all(np.isfinite(result))


# -- base_cd (terminal base drag) ------------------------------------------------------------


def _reference_area(diameter: float) -> float:
    return math.pi / 4.0 * diameter**2


def _minimal_geometry(**overrides: object) -> VehicleGeometry:
    data: dict = {
        "nose": {"length": 0.3, "base_diameter": 0.1, "shape": "conical"},
        "forward_tube": {"length": 0.5, "diameter": 0.1},
        "fins": {
            "count": 4,
            "root_chord": 0.1,
            "tip_chord": 0.05,
            "semispan": 0.08,
            "sweep_length": 0.04,
            "thickness": 0.004,
            "profile": "square",
            "station": 0.6,
        },
    }
    data.update(overrides)
    return VehicleGeometry.model_validate(data)


def test_base_cd_matches_a_hand_computed_value_while_coasting() -> None:
    # d_base = 0.1 (the lone forward_tube's own diameter, no transitions -- base_diameter ==
    # forward_tube.diameter). motor_exit_area=0 (coasting). reference_area deliberately larger
    # than the vehicle's own (0.2 m caliber) so the area ratio is not trivially 1.
    geometry = _minimal_geometry()
    assert geometry.base_diameter == pytest.approx(0.1)
    reference_area = _reference_area(0.2)
    mach = np.array([0.5])

    result = base_cd(geometry, mach, motor_exit_area=0.0, reference_area=reference_area)

    # area = pi/4*0.1**2 - 0; ratio to reference_area (pi/4*0.2**2) = (0.1/0.2)**2 = 0.25.
    # base_cd_component(0.5) = 0.1525.
    expected = 0.1525 * 0.25
    assert result[0] == pytest.approx(expected, rel=1e-12)


def test_base_cd_is_exactly_zero_when_motor_exit_area_equals_the_base_area() -> None:
    # Sanity check from §7.6: "a base the same size as the motor exit generates no base drag at
    # all" -- the degenerate burning case.
    geometry = _minimal_geometry()
    d_base = geometry.base_diameter
    motor_exit_area = math.pi / 4.0 * d_base**2
    reference_area = _reference_area(0.3)
    mach = np.array([0.3, 0.8, 1.5, 3.0])

    result = base_cd(geometry, mach, motor_exit_area=motor_exit_area, reference_area=reference_area)

    assert np.all(result == 0.0)


def test_base_cd_is_vectorized_over_a_mach_array() -> None:
    geometry = _minimal_geometry()
    mach = np.linspace(0.0, 3.0, 7)
    result = base_cd(geometry, mach, motor_exit_area=0.0, reference_area=geometry.reference_area)
    assert result.shape == mach.shape


def test_base_cd_raises_when_motor_exit_area_exceeds_the_base_disk_area() -> None:
    # architecture §12.4 (Class D): "every term is non-negative across the Mach grid" --
    # motor_exit_area > pi/4*d_base**2 would otherwise silently produce a negative C_D,base
    # (code-review finding, RP-025). A base smaller than the motor's own nozzle is a build
    # error, not a case this function should paper over by clamping.
    geometry = _minimal_geometry()
    d_base = geometry.base_diameter
    oversized_motor_exit_area = 2.0 * math.pi / 4.0 * d_base**2
    mach = np.array([0.5])

    with pytest.raises(ModelError):
        base_cd(
            geometry,
            mach,
            motor_exit_area=oversized_motor_exit_area,
            reference_area=geometry.reference_area,
        )


# -- base_step_cd (inter-component annulus steps) ---------------------------------------------


def _full_stack_geometry(tail_fore_diameter: float) -> VehicleGeometry:
    # Mirrors tests/unit/config/test_geometry.py's own "Fixture B" full stack (same numbers),
    # with `tail_transition.fore_diameter` as the one varying knob: 0.08 reproduces a "clean"
    # geometry (matches aft_tube.diameter exactly, no step); 0.06 reproduces a genuine, legal
    # rearward step-down (D3 option A).
    data = {
        "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
        "forward_tube": {"length": 0.3, "diameter": 0.1},
        "mid_transition": {"length": 0.1, "fore_diameter": 0.1, "aft_diameter": 0.08},
        "aft_tube": {"length": 0.2, "diameter": 0.08},
        "tail_transition": {
            "length": 0.05,
            "fore_diameter": tail_fore_diameter,
            "aft_diameter": 0.04,
        },
        "fins": {
            "count": 3,
            "root_chord": 0.1,
            "tip_chord": 0.03,
            "semispan": 0.05,
            "sweep_length": 0.02,
            "thickness": 0.002,
            "profile": "rounded",
            "station": 0.25,
        },
    }
    return VehicleGeometry.model_validate(data)


def test_base_step_cd_is_identically_zero_on_a_clean_geometry() -> None:
    # tail_transition.fore_diameter == aft_tube.diameter exactly -- every adjacent pair in the
    # component stack matches, so there is no annulus step anywhere (mandatory per the ticket:
    # exactly 0.0, not just small).
    geometry = _full_stack_geometry(tail_fore_diameter=0.08)
    mach = np.array([0.3, 0.8, 1.5, 3.0])

    result = base_step_cd(geometry, mach, reference_area=geometry.reference_area)

    assert np.all(result == 0.0)


def test_base_step_cd_matches_a_hand_computed_value_for_a_genuine_rearward_step() -> None:
    # aft_tube.diameter=0.08 (r_upstream=0.04) narrows to tail_transition.fore_diameter=0.06
    # (r_downstream=0.03) -- a legal rearward step-down per RP-017's D3 rule. Hand-computed:
    # area = pi*(0.04**2 - 0.03**2) = pi*0.0007; reference_area = pi/4*0.1**2 (max_body_diameter
    # is 0.1, from nose/forward_tube/mid_transition.fore_diameter). ratio = 4*0.0007/0.01 = 0.28.
    geometry = _full_stack_geometry(tail_fore_diameter=0.06)
    assert geometry.reference_area == pytest.approx(math.pi / 4.0 * 0.1**2)
    mach = np.array([0.5])

    result = base_step_cd(geometry, mach, reference_area=geometry.reference_area)

    expected = 0.1525 * 0.28  # base_cd_component(0.5) * ratio
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_base_step_cd_raises_on_a_forward_facing_step() -> None:
    # VehicleGeometry's own public constructor already rejects a forward-facing step (RP-017
    # §4.3 rule 2), so this defensive branch is unreachable through the normal API -- bypass
    # validation via model_construct (pydantic's documented, explicitly-unvalidated
    # constructor) to exercise base_step_cd's own guard directly, the same "regression test for
    # an otherwise-unreachable defensive branch" pattern this file's own
    # test_base_cd_component_does_not_raise_a_runtime_warning_at_mach_zero already uses for its
    # analogous Ma=0 guard (code-review finding, RP-025).
    nose = NoseCone(length=0.2, base_diameter=0.1, shape="conical")
    forward_tube = BodyTube(length=0.3, diameter=0.1)
    mid_transition = Transition(length=0.1, fore_diameter=0.1, aft_diameter=0.08)
    aft_tube = BodyTube(length=0.2, diameter=0.08)
    # fore_diameter=0.09 > aft_tube.diameter=0.08 -- a forward-facing step, illegal geometry.
    tail_transition = Transition(length=0.05, fore_diameter=0.09, aft_diameter=0.04)
    fins = FinSet(
        count=3,
        root_chord=0.1,
        tip_chord=0.03,
        semispan=0.05,
        sweep_length=0.02,
        thickness=0.002,
        profile="rounded",
        station=0.25,
    )
    invalid_geometry = VehicleGeometry.model_construct(
        nose=nose,
        forward_tube=forward_tube,
        mid_transition=mid_transition,
        aft_tube=aft_tube,
        tail_transition=tail_transition,
        fins=fins,
        launch_lug=None,
        surface_roughness_m=20e-6,
    )
    mach = np.array([0.5])

    with pytest.raises(ModelError):
        base_step_cd(invalid_geometry, mach, reference_area=invalid_geometry.reference_area)


def test_base_step_cd_is_vectorized_over_a_mach_array() -> None:
    geometry = _full_stack_geometry(tail_fore_diameter=0.06)
    mach = np.linspace(0.0, 3.0, 7)
    result = base_step_cd(geometry, mach, reference_area=geometry.reference_area)
    assert result.shape == mach.shape


def test_base_step_cd_is_zero_on_the_minimal_two_component_geometry() -> None:
    # No mid_transition/aft_tube/tail_transition at all -- body_components has only two entries
    # (nose, forward_tube), which are forced to match exactly by VehicleGeometry's own rule 1.
    geometry = _minimal_geometry()
    mach = np.array([0.5, 2.0])
    result = base_step_cd(geometry, mach, reference_area=geometry.reference_area)
    assert np.all(result == 0.0)
