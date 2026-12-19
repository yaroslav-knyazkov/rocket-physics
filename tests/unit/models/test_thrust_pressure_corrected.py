"""models/thrust/pressure_corrected.py: `PressureCorrectedThrust` -- wraps a `ThrustModel` and
applies the ambient-pressure correction (`thrust.tex` §model:thrust:magnitude, "Ambient-pressure
correction", line 37-48):

    T(p_a) = T_meas(p_a,0) + A_e * (p_a,0 - p_a)

`T_meas(p_a,0)` is read from the wrapped base model, evaluated at the base's own reference
pressure -- composition, the same shape `CompositeGravity` uses to wrap two independently
resolved adapters, rather than a standalone adapter duplicating `ConstantThrust`'s (or any
future curve adapter's) base-value storage.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.models.protocols import ThrustModel
from rocket_physics.models.thrust.constant import ConstantThrust, ConstantThrustConfig
from rocket_physics.models.thrust.curve import ThrustCurve, ThrustCurveConfig
from rocket_physics.models.thrust.pressure_corrected import (
    PressureCorrectedThrust,
    PressureCorrectedThrustConfig,
)


def _adapter(
    thrust_n: float = 2000.0,
    reference_pressure_pa: float = 101325.0,
    nozzle_exit_area_m2: float = 0.01,
    burn_time_s: float = 10.0,
) -> PressureCorrectedThrust:
    base = ConstantThrust(ConstantThrustConfig(thrust_n=thrust_n))
    return PressureCorrectedThrust(
        base,
        PressureCorrectedThrustConfig(
            reference_pressure_pa=reference_pressure_pa,
            nozzle_exit_area_m2=nozzle_exit_area_m2,
            burn_time_s=burn_time_s,
        ),
    )


def test_the_correction_acts_only_while_the_motor_burns() -> None:
    # Thin air, so the correction is large: A_e (p0 - p_a) = 0.01 * 100000 = 1000 N.
    # The base here is a curve that drops to zero at burnout, as a real motor's does.
    curve = ThrustCurve(ThrustCurveConfig(time_s=[0.0, 2.0, 2.5], thrust_n=[2000.0, 2000.0, 0.0]))
    adapter = PressureCorrectedThrust(
        curve,
        PressureCorrectedThrustConfig(
            reference_pressure_pa=101325.0, nozzle_exit_area_m2=0.01, burn_time_s=2.5
        ),
    )
    t = np.array([0.0, 1.0, 2.5, 3.0, 50.0])
    result = adapter.thrust(t, np.full(5, 1325.0))
    np.testing.assert_allclose(result, [3000.0, 3000.0, 0.0, 0.0, 0.0])


def test_no_thrust_before_ignition_gets_a_correction_either() -> None:
    adapter = _adapter(thrust_n=0.0)
    assert adapter.thrust(np.array([-0.5]), np.array([0.0]))[0] == 0.0


def test_pressure_corrected_thrust_satisfies_the_thrust_model_protocol() -> None:
    assert isinstance(_adapter(), ThrustModel)


def test_pressure_corrected_thrust_matches_the_literal_formula_at_several_pressures() -> None:
    # T(p_a) = T_meas(p_a,0) + A_e*(p_a,0 - p_a) -- hand-computed, independent of the
    # implementation, for a base thrust of 2000 N measured at sea level (101325 Pa).
    adapter = _adapter(thrust_n=2000.0, reference_pressure_pa=101325.0, nozzle_exit_area_m2=0.01)
    t = np.array([0.0, 1.0, 2.0, 3.0])
    ambient_pressure = np.array([101325.0, 80000.0, 50000.0, 0.0])
    expected = 2000.0 + 0.01 * (101325.0 - ambient_pressure)
    np.testing.assert_allclose(adapter.thrust(t, ambient_pressure), expected)


def test_pressure_corrected_thrust_is_zero_correction_at_the_reference_pressure() -> None:
    # Sanity check: the curve reproduces its own measured value at the condition it was
    # measured at -- T(p_a,0) == T_meas(p_a,0) exactly, for any nozzle exit area.
    adapter = _adapter(thrust_n=1500.0, reference_pressure_pa=90000.0, nozzle_exit_area_m2=0.05)
    t = np.array([0.0, 1.0])
    ambient_pressure = np.array([90000.0, 90000.0])
    np.testing.assert_allclose(adapter.thrust(t, ambient_pressure), [1500.0, 1500.0])


def test_pressure_corrected_thrust_batch_matches_scalar_per_member() -> None:
    adapter = _adapter(thrust_n=500.0, reference_pressure_pa=101325.0, nozzle_exit_area_m2=0.02)
    t = np.array([[0.0, 1.0], [2.0, 3.0]])
    ambient_pressure = np.array([[101325.0, 50000.0], [0.0, 80000.0]])
    batch_result = adapter.thrust(t, ambient_pressure)
    for i in range(t.shape[0]):
        np.testing.assert_allclose(batch_result[i], adapter.thrust(t[i], ambient_pressure[i]))
