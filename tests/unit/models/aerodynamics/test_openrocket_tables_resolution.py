"""Resolution of `DEFAULT_MACH_GRID` (QA, RP-028; architecture section 10.1).

The structural tests in `test_openrocket_tables.py` only require the grid to be ascending and
finite, so a grid with one point every 0.05 Mach passed them. The drag curve has real steps
(friction at the Reynolds number where the roughness-limited regime starts, and at Ma = 1), and
it is steep through the transonic region, so the table must be fine there.
"""

from __future__ import annotations

import contextlib

import numpy as np
import pytest
from tolerances import OPENROCKET_TABLE_INTERPOLATION

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.models.aerodynamics.openrocket.buildup import drag_buildup
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference
from rocket_physics.models.aerodynamics.openrocket.tables import (
    DEFAULT_MACH_GRID,
    build_tabulated_aero_config,
)

RHO, SOUND, MU = 1.1, 340.0, 1.8e-5
_FINS = {
    "count": 3,
    "root_chord": 0.10,
    "tip_chord": 0.10,
    "semispan": 0.08,
    "sweep_length": 0.0577,
    "thickness": 0.0025,
    "profile": "square",
    "station": 1.0,
}
_VEHICLES = {
    "haack_clean": {
        "fins": _FINS,
        "launch_lug": {"count": 2, "outer_diameter": 0.01, "length": 0.01},
        "nose": {"length": 0.30, "base_diameter": 0.08, "shape": "haack", "shape_parameter": 0.0},
        "forward_tube": {"length": 1.3221, "diameter": 0.08},
    },
    "conical_with_shoulder": {
        "fins": _FINS,
        "nose": {"length": 0.25, "base_diameter": 0.06, "shape": "conical"},
        "forward_tube": {"length": 0.6, "diameter": 0.06},
        "mid_transition": {"length": 0.12, "fore_diameter": 0.06, "aft_diameter": 0.1},
        "aft_tube": {"length": 0.5, "diameter": 0.1},
    },
}


def test_default_grid_spans_the_documented_range_with_the_documented_steps() -> None:
    grid = DEFAULT_MACH_GRID

    assert grid[0] == pytest.approx(0.05)
    assert grid[-1] == pytest.approx(3.0)
    steps = np.diff(grid)
    assert np.all(steps[grid[:-1] < 1.2999] <= 0.0100001)  # fine up to Mach 1.3
    assert np.all(steps <= 0.0500001)  # never coarser than 0.05
    for landmark in (0.9, 1.0, 1.3):  # the kinks and joins of the component models
        assert np.min(np.abs(grid - landmark)) < 1e-9, landmark


@pytest.mark.parametrize("name", list(_VEHICLES))
def test_table_interpolation_tracks_the_exact_build_up_away_from_the_steps(name: str) -> None:
    geometry = VehicleGeometry.model_validate(_VEHICLES[name])
    length = geometry.total_length
    flow = FlowReference.explicit(
        density=RHO, speed_of_sound=SOUND, dynamic_viscosity=MU, reference_length=length
    )
    # The shoulder model is subsonic-only, so the builder warns for a vehicle that has one.
    expected_warning = (
        pytest.warns(UserWarning, match="shoulder")
        if ("mid_transition" in _VEHICLES[name])
        else contextlib.nullcontext()
    )
    with expected_warning:
        table = build_tabulated_aero_config(geometry, flow, mach=DEFAULT_MACH_GRID)
    fine = np.arange(0.05, 3.0, 0.0007)
    exact = drag_buildup(geometry, flow, fine).total
    interpolated = np.interp(fine, table.mach, table.cx)

    # Steps of the curve itself: the Reynolds number at which friction becomes roughness-limited,
    # Ma = 0.9 (fin leading edge), Ma = 1 (friction, nose) and Ma = 1.3. A linear table cannot
    # follow a step; it is only required to be right outside the cell that contains it.
    ratio = geometry.surface_roughness_m / length
    mach_rough = 51.0 * ratio**-1.039 * MU / (RHO * SOUND * length)
    away = np.ones_like(fine, dtype=bool)
    for step in (mach_rough, 0.9, 1.0, 1.3):
        away &= np.abs(fine - step) > 0.0105

    error = np.abs(interpolated - exact) / exact
    assert float(error[away].max()) < OPENROCKET_TABLE_INTERPOLATION.rtol
