"""`models/aerodynamics/openrocket/flow.py` (RP-020, OpenRocket-aerodynamics stage, §6.2):
`FlowReference` -- the fixed-altitude rho/a/mu bundle every drag/lift coefficient in this stage
is evaluated against, plus `reynolds(mach)` and `beta(mach)` (eq (3.13) of
`openrocket-aero-proposal.md`'s thesis numbering).

Two constructors, two different seams:

- `explicit()` is the fixture/oracle path -- no atmosphere adapter involved, so its tests are
  the ones that pin `reynolds`/`beta`'s own formulas against independently hand-computed values.
- `from_atmosphere()` is the production path, exercised against `IsaTroposphere` (whose own
  known-good reference values `test_atmosphere_isa.py` already established -- reused here, not
  re-derived) and against `ConstantAtmosphere` for the `ModelError` failure mode (§6.2: a
  density-only adapter must fail loudly, not silently produce `NaN`).
"""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference
from rocket_physics.models.atmosphere.constant import ConstantAtmosphere, ConstantAtmosphereConfig
from rocket_physics.models.atmosphere.isa import IsaTroposphere, IsaTroposphereConfig

# -- explicit() -------------------------------------------------------------------------------


def test_explicit_sets_every_field_exactly_as_given() -> None:
    flow = FlowReference.explicit(
        density=1.2, speed_of_sound=340.0, dynamic_viscosity=1.8e-5, reference_length=0.5
    )
    assert flow.density == 1.2
    assert flow.speed_of_sound == 340.0
    assert flow.dynamic_viscosity == 1.8e-5
    assert flow.reference_length == 0.5


def test_reynolds_matches_a_hand_computed_value_for_a_batch_of_mach_numbers() -> None:
    # Re = rho * (Ma*a) * L / mu, standalone calculation with density=1.2, a=340.0, mu=1.8e-5,
    # reference_length=0.5.
    flow = FlowReference.explicit(
        density=1.2, speed_of_sound=340.0, dynamic_viscosity=1.8e-5, reference_length=0.5
    )
    mach = np.array([0.3, 1.0, 2.0])
    expected = [3399999.9999999995, 11333333.333333334, 22666666.666666668]
    np.testing.assert_allclose(flow.reynolds(mach), expected, rtol=1e-9)


def test_reynolds_increases_monotonically_with_mach() -> None:
    flow = FlowReference.explicit(
        density=1.2, speed_of_sound=340.0, dynamic_viscosity=1.8e-5, reference_length=0.5
    )
    mach = np.linspace(0.1, 3.0, 20)
    reynolds = flow.reynolds(mach)
    assert np.all(np.diff(reynolds) > 0.0)


def test_beta_matches_a_hand_computed_value_for_a_batch_of_mach_numbers() -> None:
    # beta = sqrt(|Ma**2 - 1|), eq (3.13), standalone calculation.
    flow = FlowReference.explicit(
        density=1.2, speed_of_sound=340.0, dynamic_viscosity=1.8e-5, reference_length=0.5
    )
    mach = np.array([0.0, 0.5, 1.0, 1.5, 2.0])
    expected = [1.0, 0.8660254037844386, 0.0, 1.118033988749895, 1.7320508075688772]
    np.testing.assert_allclose(flow.beta(mach), expected, rtol=1e-12)


def test_beta_is_zero_exactly_at_mach_one() -> None:
    flow = FlowReference.explicit(
        density=1.2, speed_of_sound=340.0, dynamic_viscosity=1.8e-5, reference_length=0.5
    )
    assert flow.beta(np.array([1.0]))[0] == pytest.approx(0.0, abs=1e-12)


# -- from_atmosphere() --------------------------------------------------------------------------


def test_from_atmosphere_fills_density_and_speed_of_sound_from_the_isa_adapter() -> None:
    # Sea-level ISA reference values, already established in test_atmosphere_isa.py:
    # T=288.15, rho=1.225000018124288, a=340.293988026089 -- reused here, not re-derived.
    adapter = IsaTroposphere(IsaTroposphereConfig())
    flow = FlowReference.from_atmosphere(adapter, altitude=0.0, reference_length=2.5)
    assert flow.density == pytest.approx(1.225000018124288, rel=1e-9)
    assert flow.speed_of_sound == pytest.approx(340.293988026089, rel=1e-9)
    assert flow.reference_length == 2.5


def test_from_atmosphere_computes_viscosity_via_sutherlands_law_from_ambient_temperature() -> None:
    # mu(288.15) = 1.716e-5 * (288.15/273.15)^1.5 * (273.15+110.4)/(288.15+110.4), a standalone
    # calculation of the paper's own Sutherland formula -- independent of calling
    # models.atmosphere.viscosity.dynamic_viscosity directly.
    adapter = IsaTroposphere(IsaTroposphereConfig())
    flow = FlowReference.from_atmosphere(adapter, altitude=0.0, reference_length=2.5)
    assert flow.dynamic_viscosity == pytest.approx(1.7892976260350732e-05, rel=1e-9)


def test_from_atmosphere_at_the_tropopause_boundary_matches_hand_computed_values() -> None:
    # h=11000 m reference values, already established in test_atmosphere_isa.py: T=216.65,
    # rho=0.3639176481016034, a=295.0694935090715; mu(216.65) is this test's own standalone
    # Sutherland-law calculation.
    adapter = IsaTroposphere(IsaTroposphereConfig())
    flow = FlowReference.from_atmosphere(adapter, altitude=11000.0, reference_length=2.5)
    assert flow.density == pytest.approx(0.3639176481016034, rel=1e-9)
    assert flow.speed_of_sound == pytest.approx(295.0694935090715, rel=1e-9)
    assert flow.dynamic_viscosity == pytest.approx(1.4215474148823518e-05, rel=1e-9)


def test_from_atmosphere_raises_model_error_without_temperature_or_speed_of_sound() -> None:
    # ConstantAtmosphere only ever fills `density` (models/atmosphere/constant.py) -- using it
    # here must fail loudly with ModelError, not silently propagate a NaN viscosity/Reynolds.
    adapter = ConstantAtmosphere(ConstantAtmosphereConfig(density_kg_m3=1.2))
    with pytest.raises(ModelError):
        FlowReference.from_atmosphere(adapter, altitude=0.0, reference_length=2.5)
