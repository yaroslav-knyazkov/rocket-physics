"""`models/aerodynamics/openrocket/tables.py` (RP-028, architecture §10): pure packaging of the
drag/normal-force build-ups into the configs the existing adapters already read."""

from __future__ import annotations

import numpy as np
import pytest
from tolerances import ANALYTIC

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.linearized import LinearizedAero
from rocket_physics.models.aerodynamics.openrocket.buildup import drag_buildup
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference
from rocket_physics.models.aerodynamics.openrocket.normal_force import normal_force_coefficients
from rocket_physics.models.aerodynamics.openrocket.tables import (
    DEFAULT_MACH_GRID,
    build_linearized_aero_config,
    build_stability_diagnostics,
    build_tabulated_aero_config,
)
from rocket_physics.models.aerodynamics.tabulated import TabulatedAero
from rocket_physics.models.protocols import ControlState, FlowState


def _geometry() -> VehicleGeometry:
    return VehicleGeometry.model_validate(
        {
            "nose": {
                "length": 0.30,
                "base_diameter": 0.08,
                "shape": "haack",
                "shape_parameter": 0.0,
            },
            "forward_tube": {"length": 1.3221, "diameter": 0.08},
            "fins": {
                "count": 3,
                "root_chord": 0.10,
                "tip_chord": 0.10,
                "semispan": 0.08,
                "sweep_length": 0.0577,
                "thickness": 0.0025,
                "profile": "square",
                "station": 1.2,
            },
            "launch_lug": {"count": 2, "outer_diameter": 0.010, "length": 0.010},
        }
    )


def _flow(geometry: VehicleGeometry) -> FlowReference:
    return FlowReference.explicit(
        density=1.1,
        speed_of_sound=340.0,
        dynamic_viscosity=1.8e-5,
        reference_length=geometry.total_length,
    )


# -- tabulated -----------------------------------------------------------------------------------


def test_tabulated_config_carries_the_build_up_total_as_cx() -> None:
    geometry = _geometry()
    flow = _flow(geometry)
    mach = np.array([0.2, 0.6, 0.95, 1.2, 2.0])

    config = build_tabulated_aero_config(geometry, flow, mach=mach)

    np.testing.assert_allclose(config.mach, mach)
    np.testing.assert_allclose(config.cx, drag_buildup(geometry, flow, mach).total)
    assert config.cz is None
    assert config.alpha_z is None


def test_tabulated_config_burning_switch_lowers_cx() -> None:
    geometry = _geometry()
    flow = _flow(geometry)
    mach = np.array([0.3, 0.9, 2.0])

    coasting = build_tabulated_aero_config(geometry, flow, mach=mach)
    burning = build_tabulated_aero_config(
        geometry, flow, mach=mach, burning=True, motor_exit_area=0.2 * geometry.reference_area
    )

    assert all(b < c for b, c in zip(burning.cx, coasting.cx, strict=True))


def test_tabulated_config_rejects_an_unsorted_mach_grid() -> None:
    geometry = _geometry()
    with pytest.raises(ModelError, match="ascending"):
        build_tabulated_aero_config(geometry, _flow(geometry), mach=np.array([0.5, 0.3, 0.9]))


def test_tabulated_config_rejects_a_repeated_mach_value() -> None:
    geometry = _geometry()
    with pytest.raises(ModelError, match="ascending"):
        build_tabulated_aero_config(geometry, _flow(geometry), mach=np.array([0.3, 0.3, 0.9]))


def test_default_mach_grid_is_ascending_and_builds_a_finite_table() -> None:
    geometry = _geometry()
    config = build_tabulated_aero_config(geometry, _flow(geometry), mach=DEFAULT_MACH_GRID)

    assert np.all(np.diff(DEFAULT_MACH_GRID) > 0.0)
    assert DEFAULT_MACH_GRID[0] == pytest.approx(0.05)
    assert DEFAULT_MACH_GRID[-1] == pytest.approx(3.0)
    assert np.all(np.isfinite(config.cx))


def test_tabulated_adapter_reads_the_built_table() -> None:
    geometry = _geometry()
    flow = _flow(geometry)
    config = build_tabulated_aero_config(geometry, flow, mach=DEFAULT_MACH_GRID)
    adapter = TabulatedAero(config)
    mach = np.array([0.5])
    state = FlowState(mach=mach, angle_of_attack=np.zeros(1))

    result = adapter.coefficients(state, ControlState(values={}))

    expected = drag_buildup(geometry, flow, mach).total
    assert result.drag[0] == pytest.approx(expected[0], rel=1e-2)


# -- linearized ----------------------------------------------------------------------------------


def test_linearized_config_is_the_build_up_evaluated_at_the_reference_mach() -> None:
    geometry = _geometry()
    flow = _flow(geometry)

    config = build_linearized_aero_config(geometry, flow, reference_mach=0.6)

    at_ref = np.array([0.6])
    assert config.c_x0 == pytest.approx(
        float(drag_buildup(geometry, flow, at_ref).total[0]), rel=ANALYTIC.rtol
    )
    assert config.c_z_alpha == pytest.approx(
        float(normal_force_coefficients(geometry, at_ref).c_z_alpha[0]), rel=ANALYTIC.rtol
    )


def test_linearized_adapter_accepts_the_built_config() -> None:
    geometry = _geometry()
    config = build_linearized_aero_config(geometry, _flow(geometry), reference_mach=0.3)

    adapter = LinearizedAero(config)

    assert adapter is not None
    assert config.c_x0 > 0.0
    assert config.c_z_alpha > 0.0


# -- stability diagnostics -----------------------------------------------------------------------


def test_stability_diagnostics_pairs_slope_and_cp_with_the_reference_diameter() -> None:
    geometry = _geometry()
    mach = np.array([0.1, 0.5, 0.9])  # the lift build-up is subsonic-only

    diagnostics = build_stability_diagnostics(geometry, mach=mach)

    breakdown = normal_force_coefficients(geometry, mach)
    np.testing.assert_allclose(diagnostics.mach, mach)
    np.testing.assert_allclose(diagnostics.c_z_alpha, breakdown.c_z_alpha)
    np.testing.assert_allclose(diagnostics.x_cp, breakdown.x_cp)
    assert diagnostics.reference_diameter == geometry.reference_diameter
