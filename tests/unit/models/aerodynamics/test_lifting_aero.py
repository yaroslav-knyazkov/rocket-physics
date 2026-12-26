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


# -- AD-4: normal_force(mach, alpha_t) -----------------------------------------------------------


def test_adapters_carry_normal_force_in_the_protocol() -> None:
    for aero in (BuildupLiftingAero(_geometry()), TableLiftingAero(_table())):
        assert callable(aero.normal_force)


def test_the_tabulated_normal_force_stays_within_the_error_bound_of_the_exact_one() -> None:
    from rocket_physics.models.aerodynamics.openrocket.normal_force import normal_force_at_alpha

    aero = BuildupLiftingAero(_geometry())
    rng = np.random.default_rng(11)
    mach = np.concatenate([rng.uniform(0.0, 3.0, 20000), rng.uniform(0.4, 2.1, 20000)])
    alpha = rng.uniform(0.0, np.pi, mach.size)
    c_n, x_cp = aero.normal_force(mach, alpha)
    exact_c_n, exact_x_cp = normal_force_at_alpha(_geometry(), mach, alpha)
    assert c_n.shape == mach.shape and x_cp.shape == mach.shape
    big = exact_c_n > 1e-3
    assert np.max(np.abs(c_n[big] / exact_c_n[big] - 1.0)) < 1e-6
    assert np.max(np.abs(x_cp[big] - exact_x_cp[big])) < 1e-6


def test_the_small_alpha_limit_of_normal_force_is_normal_slope() -> None:
    aero = BuildupLiftingAero(_geometry())
    mach = np.array([0.1, 0.7, 1.2, 2.0, 2.9])
    slope, x_cp = aero.normal_slope(mach)
    c_n, x_cp_alpha = aero.normal_force(mach, np.full(5, 1e-9))
    assert c_n / 1e-9 == pytest.approx(slope, rel=1e-7)
    assert x_cp_alpha == pytest.approx(x_cp, abs=1e-7)


def test_normal_force_vanishes_at_zero_and_pi_with_a_finite_cp() -> None:
    aero = BuildupLiftingAero(_geometry())
    c_n, x_cp = aero.normal_force(np.array([0.5, 0.5]), np.array([0.0, np.pi]))
    assert np.all(np.abs(c_n) < 1e-12)
    assert np.all(np.isfinite(x_cp))


def test_buildup_normal_force_above_mach_three_raises() -> None:
    with pytest.raises(ModelError, match="table"):
        BuildupLiftingAero(_geometry()).normal_force(np.array([3.2]), np.array([0.1]))


def test_table_normal_force_is_the_slope_times_alpha() -> None:
    aero = TableLiftingAero(_table())
    mach, alpha = np.array([0.5, 2.0]), np.array([0.1, 0.3])
    slope, x_cp = aero.normal_slope(mach)
    c_n, x_cp_alpha = aero.normal_force(mach, alpha)
    assert c_n == pytest.approx(slope * alpha)
    assert x_cp_alpha == pytest.approx(x_cp)


def test_table_normal_force_outside_the_mach_range_raises() -> None:
    with pytest.raises(ModelError, match="Extend the table"):
        TableLiftingAero(_table()).normal_force(np.array([3.5]), np.array([0.1]))
