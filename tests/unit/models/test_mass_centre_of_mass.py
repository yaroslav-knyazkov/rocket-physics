"""models/mass/centre_of_mass.py -- RP-029: the one subsection mass.tex's own model-coverage audit
flagged with no `\\notsim` marker at all, `x_m(t)` (mass.tex §model:mass:cm).

A pure, un-registered L1 helper (same seam shape as `aerodynamics/barrowman.py`) -- a diagnostic
input (static margin/thrust-moment history, deferred to RP-030), not something any run's state
vector consumes, so there is no `protocols.py` change and no registry entry here.

`x_p` (the propellant station) is held constant in this stage: mass.tex allows a moving `x_p(t)`
in principle, but nothing in the config describes a grain geometry, so no burn-front model is
built. `propellant_mass(t)` is linear-burn depletion, the same shape `LinearBurnMass.flow_rate`
already uses -- its mandatory property here is `-d/dt propellant_mass(t) == flow_rate(t)`.
"""

from __future__ import annotations

import numpy as np
from tolerances import ANALYTIC, FLOAT_EPSILON

from rocket_physics.models.mass.centre_of_mass import CentreOfMass, CentreOfMassConfig
from rocket_physics.models.mass.linear_burn import LinearBurnMass, LinearBurnMassConfig

_M_S = 4.5  # inert mass (dry + casing), kg
_X_S = 0.6  # inert station, m aft of the nose tip
_M_PROP0 = 0.5  # propellant mass at ignition, kg
_X_P = 0.7  # propellant station (constant in this stage), m aft of the nose tip
_BURN_TIME = 2.0  # s


def _adapter() -> CentreOfMass:
    return CentreOfMass(
        CentreOfMassConfig(
            inert_mass_kg=_M_S,
            inert_station_m=_X_S,
            propellant_mass_kg=_M_PROP0,
            propellant_station_m=_X_P,
            burn_time_s=_BURN_TIME,
        )
    )


def test_station_at_ignition_is_the_propellant_weighted_two_point_lever_arm() -> None:
    # t=0: m_prop(0) = m_prop0 in full, so x_m(0) is the plain two-point lever arm.
    adapter = _adapter()
    expected = (_M_S * _X_S + _M_PROP0 * _X_P) / (_M_S + _M_PROP0)
    np.testing.assert_allclose(adapter.station(np.array([0.0])), [expected])


def test_station_at_and_after_burnout_collapses_to_the_inert_station() -> None:
    # m_prop(t) = 0 for t >= burn_time, so x_m(t) == x_s exactly (the propellant term vanishes).
    adapter = _adapter()
    t = np.array([_BURN_TIME, _BURN_TIME + 1.0, _BURN_TIME + 100.0])
    np.testing.assert_allclose(adapter.station(t), [_X_S, _X_S, _X_S])


def test_station_at_the_midpoint_of_the_burn_matches_the_hand_computed_value() -> None:
    # t = burn_time/2: m_prop(t) = m_prop0 * (1 - 0.5) = m_prop0/2.
    adapter = _adapter()
    m_prop_mid = _M_PROP0 * 0.5
    expected = (_M_S * _X_S + m_prop_mid * _X_P) / (_M_S + m_prop_mid)
    np.testing.assert_allclose(adapter.station(np.array([_BURN_TIME / 2.0])), [expected])


def test_propellant_mass_before_ignition_is_the_full_load() -> None:
    adapter = _adapter()
    np.testing.assert_allclose(adapter.propellant_mass(np.array([-1.0, -0.001])), [_M_PROP0] * 2)


def test_propellant_mass_is_clamped_to_zero_after_burnout() -> None:
    adapter = _adapter()
    t = np.array([_BURN_TIME, _BURN_TIME + 5.0])
    np.testing.assert_allclose(adapter.propellant_mass(t), [0.0, 0.0])


def test_propellant_mass_depletion_matches_linear_burn_flow_rate_derivative() -> None:
    # Mandatory property: -d/dt propellant_mass(t) == LinearBurnMass.flow_rate(t). Checked by
    # central finite difference on a grid spanning before-ignition, mid-burn and after-burnout,
    # deliberately avoiding the two kinks at t=0 and t=burn_time where a one-sided slope makes a
    # central difference meaningless. Reuses the project's existing oracle-agreement convention
    # (tests/properties/test_integrator.py): rtol=ANALYTIC.rtol, atol=FLOAT_EPSILON.atol -- valid
    # here because propellant_mass(t) is exactly piecewise-linear away from the kinks, so a
    # central difference carries no truncation error at all, only floating-point slop.
    com_adapter = _adapter()
    burn_adapter = LinearBurnMass(
        LinearBurnMassConfig(propellant_mass_kg=_M_PROP0, burn_time_s=_BURN_TIME)
    )
    t = np.array([-0.3, -0.1, 0.1, 0.3, 0.6, 0.9, 1.1, 1.4, 1.7, 1.9, 2.1, 2.4])
    h = 1e-5
    numeric_derivative = (
        com_adapter.propellant_mass(t + h) - com_adapter.propellant_mass(t - h)
    ) / (2.0 * h)
    np.testing.assert_allclose(
        -numeric_derivative, burn_adapter.flow_rate(t), rtol=ANALYTIC.rtol, atol=FLOAT_EPSILON.atol
    )


def test_station_is_vectorized_over_an_array_of_times() -> None:
    adapter = _adapter()
    t = np.array([0.0, _BURN_TIME / 2.0, _BURN_TIME])
    batch_result = adapter.station(t)
    for i in range(t.shape[0]):
        np.testing.assert_allclose(batch_result[i], adapter.station(t[i : i + 1])[0])


def test_propellant_mass_is_vectorized_over_an_array_of_times() -> None:
    adapter = _adapter()
    t = np.array([-1.0, 0.0, 1.0, _BURN_TIME, _BURN_TIME + 1.0])
    batch_result = adapter.propellant_mass(t)
    for i in range(t.shape[0]):
        np.testing.assert_allclose(batch_result[i], adapter.propellant_mass(t[i : i + 1])[0])
