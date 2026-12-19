"""models/atmosphere/viscosity.py: Sutherland's law dynamic viscosity, a pure function of
ambient temperature.

Seam: `dynamic_viscosity(temperature: np.ndarray) -> np.ndarray` (module-level function, not a
field on `AtmosphereState` or a protocol method -- deliberate, per the ticket's placement note).

The expected values below are independently hand-computed from the paper's own formula
(atmosphere.tex §model:atmosphere:viscosity) with its own literal constants, in a standalone
calculation, not by calling this module -- the same convention `test_atmosphere_isa.py` uses.
"""

import numpy as np

from rocket_physics.models.atmosphere.viscosity import dynamic_viscosity


def test_dynamic_viscosity_at_the_reference_temperature_equals_the_reference_viscosity() -> None:
    # At T = T_ref, (T/T_ref)^1.5 = 1 and (T_ref+S)/(T+S) = 1, so mu(T_ref) = mu_ref exactly --
    # a sanity point independent of any rounding in the general formula.
    temperature = np.array([273.15])
    np.testing.assert_allclose(dynamic_viscosity(temperature), [1.716e-5], rtol=1e-12)


def test_dynamic_viscosity_matches_a_hand_computed_value_at_220_kelvin() -> None:
    # mu(220) = 1.716e-5 * (220/273.15)^1.5 * (273.15+110.4)/(220+110.4), standalone calculation.
    temperature = np.array([220.0])
    np.testing.assert_allclose(dynamic_viscosity(temperature), [1.4398970631226484e-05], rtol=1e-9)


def test_dynamic_viscosity_matches_a_hand_computed_value_at_300_kelvin() -> None:
    # mu(300) = 1.716e-5 * (300/273.15)^1.5 * (273.15+110.4)/(300+110.4), standalone calculation.
    temperature = np.array([300.0])
    np.testing.assert_allclose(dynamic_viscosity(temperature), [1.8459162511975804e-05], rtol=1e-9)


def test_dynamic_viscosity_matches_the_matlab_reference_code_collapsed_form() -> None:
    # The MATLAB reference code pre-multiplies the leading coefficient:
    # mu_matlab(T) = 1.458e-6 * T^1.5 / (T + 110.4), where
    # 1.458e-6 ~= mu_ref * (T_ref+S) / T_ref**1.5 = 1.716e-5 * 383.55 / 273.15**1.5. Same law, same
    # S, a differently-grouped mu_ref/T_ref**1.5 term -- the two forms must agree to within the
    # MATLAB literal's own rounding (~5e-5 relative, independently confirmed during architecture).
    temperature = np.array([220.0, 273.15, 300.0])
    matlab_form = 1.458e-6 * temperature**1.5 / (temperature + 110.4)
    np.testing.assert_allclose(dynamic_viscosity(temperature), matlab_form, rtol=1e-4)


def test_dynamic_viscosity_supports_a_batch_of_temperatures() -> None:
    temperature = np.array([220.0, 273.15, 300.0])
    expected = [1.4398970631226484e-05, 1.716e-5, 1.8459162511975804e-05]
    np.testing.assert_allclose(dynamic_viscosity(temperature), expected, rtol=1e-9)


def test_dynamic_viscosity_increases_monotonically_with_temperature() -> None:
    # Sutherland's law is monotone increasing over the realistic atmospheric range -- a property
    # check independent of the exact literal values above.
    temperature = np.linspace(216.65, 300.0, 50)
    viscosity = dynamic_viscosity(temperature)
    assert np.all(np.diff(viscosity) > 0.0)
