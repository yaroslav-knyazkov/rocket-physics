"""models/aerodynamics/lifting.py: the `LiftingAero` contract and its two adapters."""

import numpy as np
import pytest

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.lifting import (
    BuildupLiftingAero,
    NormalForceTable,
    TableLiftingAero,
)
from rocket_physics.models.aerodynamics.openrocket.normal_force import normal_force_coefficients
from rocket_physics.models.protocols import LiftingAero


def _geometry() -> VehicleGeometry:
    return VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.1},
            "fins": {
                "count": 3,
                "root_chord": 0.1,
                "tip_chord": 0.05,
                "semispan": 0.08,
                "sweep_length": 0.0,
                "thickness": 0.004,
                "profile": "square",
                "station": 0.3,
            },
        }
    )


def _table() -> NormalForceTable:
    return NormalForceTable(
        mach=(0.0, 1.0, 3.0), c_n_alpha=(10.0, 14.0, 8.0), x_cp_m=(0.40, 0.42, 0.50)
    )


def test_adapters_satisfy_the_protocol() -> None:
    assert isinstance(BuildupLiftingAero(_geometry()), LiftingAero)
    assert isinstance(TableLiftingAero(_table()), LiftingAero)


def test_buildup_returns_the_openrocket_slope_and_cp_up_to_mach_three() -> None:
    mach = np.array([0.1, 0.9, 1.3, 2.0, 3.0])
    slope, x_cp = BuildupLiftingAero(_geometry()).normal_slope(mach)
    want = normal_force_coefficients(_geometry(), mach)
    assert slope == pytest.approx(want.c_z_alpha)
    assert x_cp == pytest.approx(want.x_cp)
    assert np.all(slope > 0.0)
    assert np.all((x_cp > 0.0) & (x_cp < 0.45))  # inside the vehicle (fin root ends at 0.4)


def test_the_tabulated_buildup_stays_within_1e6_of_the_exact_one() -> None:
    aero = BuildupLiftingAero(_geometry())
    rng = np.random.default_rng(7)
    mach = np.concatenate([rng.uniform(0.0, 3.0, 20000), rng.uniform(0.8, 1.6, 20000)])
    slope, x_cp = aero.normal_slope(mach)
    exact_slope, exact_x_cp = aero.exact_normal_slope(mach)
    assert np.max(np.abs(slope / exact_slope - 1.0)) < 1e-6
    assert np.max(np.abs(x_cp / exact_x_cp - 1.0)) < 1e-6


def test_the_body_terms_cache_changes_no_number() -> None:
    mach = np.array([0.3, 0.95, 1.2, 2.5])
    from rocket_physics.models.aerodynamics.openrocket.normal_force import body_normal_terms

    cached = normal_force_coefficients(_geometry(), mach, body_normal_terms(_geometry()))
    plain = normal_force_coefficients(_geometry(), mach)
    assert np.array_equal(cached.c_z_alpha, plain.c_z_alpha)
    assert np.array_equal(cached.x_cp, plain.x_cp)


def test_buildup_above_mach_three_raises() -> None:
    with pytest.raises(ModelError, match="table"):
        BuildupLiftingAero(_geometry()).normal_slope(np.array([2.0, 3.2]))


def test_table_interpolates_linearly() -> None:
    slope, x_cp = TableLiftingAero(_table()).normal_slope(np.array([0.5, 2.0]))
    assert slope == pytest.approx([12.0, 11.0])
    assert x_cp == pytest.approx([0.41, 0.46])


def test_table_returns_its_own_nodes_exactly() -> None:
    slope, x_cp = TableLiftingAero(_table()).normal_slope(np.array([0.0, 3.0]))
    assert slope == pytest.approx([10.0, 8.0])
    assert x_cp == pytest.approx([0.40, 0.50])


@pytest.mark.parametrize("mach", [-0.1, 3.0001])
def test_table_does_not_extrapolate_or_hold_its_ends(mach: float) -> None:
    with pytest.raises(ModelError, match="covers Ma"):
        TableLiftingAero(_table()).normal_slope(np.array([1.0, mach]))


def test_table_validation() -> None:
    with pytest.raises(ValueError, match="same length"):
        NormalForceTable(mach=(0.0, 1.0), c_n_alpha=(1.0,), x_cp_m=(0.1, 0.2))
    with pytest.raises(ValueError, match="strictly increasing"):
        NormalForceTable(mach=(0.0, 0.0), c_n_alpha=(1.0, 2.0), x_cp_m=(0.1, 0.2))
