"""models/mass/properties.py: centre of mass and inertia tensor from the mass state.

Expected values are a direct parallel-axis sum about the combined centre of mass, written out here
(not the reduced-mass shortcut the module uses).
"""

import math

import numpy as np
import pytest

from rocket_physics.models.mass.properties import MassProperties, MassPropertiesConfig

M_DRY, X_DRY = 10.0, 1.2
M_P0, X_P = 4.0, 1.8
I_DRY = (0.02, 3.0, 3.1)
I_P0 = (0.01, 0.2, 0.2)


def _explicit_config() -> MassPropertiesConfig:
    return MassPropertiesConfig.model_validate(
        {
            "dry_mass_kg": M_DRY,
            "dry_cg_m": X_DRY,
            "dry_inertia": {"roll": I_DRY[0], "pitch": I_DRY[1], "yaw": I_DRY[2]},
            "propellant_mass_kg": M_P0,
            "propellant_station_m": X_P,
            "propellant_inertia": {"roll": I_P0[0], "pitch": I_P0[1], "yaw": I_P0[2]},
        }
    )


GRAIN = {"length_m": 0.6, "outer_diameter_m": 0.1, "core_diameter_m": 0.03}


def _grain_config() -> MassPropertiesConfig:
    data = _explicit_config().model_dump()
    data["propellant_inertia"] = None
    data["grain"] = GRAIN
    return MassPropertiesConfig.model_validate(data)


def _direct_sum(m_p: float, i_p: tuple[float, float, float]) -> tuple[float, np.ndarray]:
    x_cg = (M_DRY * X_DRY + m_p * X_P) / (M_DRY + m_p)
    inertia = np.diag(I_DRY) + np.diag(i_p)
    # Parallel axis along x: adds m d^2 to the two transverse moments only.
    shift = M_DRY * (X_DRY - x_cg) ** 2 + m_p * (X_P - x_cg) ** 2
    inertia[1, 1] += shift
    inertia[2, 2] += shift
    return x_cg, inertia


def test_full_tank_matches_the_direct_parallel_axis_sum() -> None:
    x_cg, inertia = MassProperties(_explicit_config()).at(np.array([M_DRY + M_P0]))
    want_x, want_i = _direct_sum(M_P0, I_P0)
    assert x_cg[0] == pytest.approx(want_x)
    assert inertia[0] == pytest.approx(want_i)


def test_explicit_inertia_scales_with_the_propellant_left() -> None:
    x_cg, inertia = MassProperties(_explicit_config()).at(np.array([M_DRY + 1.0]))
    want_x, want_i = _direct_sum(1.0, tuple(v * 1.0 / M_P0 for v in I_P0))
    assert x_cg[0] == pytest.approx(want_x)
    assert inertia[0] == pytest.approx(want_i)


def test_burnout_leaves_the_dry_rocket_and_extra_mass_is_clipped() -> None:
    props = MassProperties(_explicit_config())
    x_cg, inertia = props.at(np.array([M_DRY, M_DRY - 0.5]))
    assert x_cg == pytest.approx([X_DRY, X_DRY])
    assert inertia[0] == pytest.approx(np.diag(I_DRY))
    assert inertia[1] == pytest.approx(np.diag(I_DRY))
    full = props.at(np.array([M_DRY + M_P0]))
    over = props.at(np.array([M_DRY + M_P0 + 2.0]))
    assert over[0] == pytest.approx(full[0])
    assert over[1] == pytest.approx(full[1])


def test_shapes_follow_the_mass_array() -> None:
    props = MassProperties(_explicit_config())
    x_cg, inertia = props.at(np.full((5,), M_DRY + 2.0))
    assert x_cg.shape == (5,) and inertia.shape == (5, 3, 3)
    x_cg, inertia = props.at(np.float64(M_DRY + 2.0))
    assert np.shape(x_cg) == () and inertia.shape == (3, 3)


def test_tensor_is_symmetric_with_zero_products_of_inertia() -> None:
    _, inertia = MassProperties(_explicit_config()).at(np.linspace(M_DRY, M_DRY + M_P0, 7))
    assert inertia == pytest.approx(np.swapaxes(inertia, -1, -2))
    off_diagonal = inertia - inertia * np.eye(3)
    assert np.abs(off_diagonal).max() == 0.0


def test_the_written_out_tensor_equals_the_general_inertia_tensor_function() -> None:
    from rocket_physics.models.mass.inertia import inertia_tensor

    for config in (_explicit_config(), _grain_config()):
        props = MassProperties(config)
        mass = np.linspace(M_DRY - 0.2, M_DRY + M_P0 + 0.2, 9)
        m_p = props.propellant_mass(mass)
        offset = np.zeros(m_p.shape + (3,))
        offset[..., 0] = X_P - X_DRY
        general = inertia_tensor(
            M_DRY,
            m_p,
            np.broadcast_to(np.diag(I_DRY), m_p.shape + (3, 3)),
            props._propellant_moments(m_p)[..., :, None] * np.eye(3),
            offset,
        )
        assert np.array_equal(props.at(mass)[1], general)


def test_grain_at_ignition_is_a_hollow_cylinder() -> None:
    outer, core, length = 0.05, 0.015, 0.6
    _, inertia = MassProperties(_grain_config()).at(np.array([M_DRY + M_P0]))
    i_p = (
        M_P0 * (outer**2 + core**2) / 2.0,
        M_P0 * (3.0 * (outer**2 + core**2) + length**2) / 12.0,
        M_P0 * (3.0 * (outer**2 + core**2) + length**2) / 12.0,
    )
    _, want = _direct_sum(M_P0, i_p)
    assert inertia[0] == pytest.approx(want)


def test_grain_core_grows_as_it_burns() -> None:
    # Half the propellant left: constant density means half the wall area, so
    # r^2 = R^2 - (R^2 - r0^2) / 2.
    outer, core0, length = 0.05, 0.015, 0.6
    m_p = M_P0 / 2.0
    core_sq = outer**2 - (outer**2 - core0**2) / 2.0
    i_roll = m_p * (outer**2 + core_sq) / 2.0
    i_transverse = m_p * (3.0 * (outer**2 + core_sq) + length**2) / 12.0
    _, inertia = MassProperties(_grain_config()).at(np.array([M_DRY + m_p]))
    _, want = _direct_sum(m_p, (i_roll, i_transverse, i_transverse))
    assert inertia[0] == pytest.approx(want)
    # The roll inertia of the grain falls more slowly than the mass (the core widens): not the
    # linear scaling of the explicit source.
    assert i_roll / (M_P0 * (outer**2 + core0**2) / 2.0) > 0.5


def test_grain_burnt_out_contributes_nothing() -> None:
    x_cg, inertia = MassProperties(_grain_config()).at(np.array([M_DRY]))
    assert x_cg[0] == pytest.approx(X_DRY)
    assert inertia[0] == pytest.approx(np.diag(I_DRY))


def test_solid_grain_without_a_core_is_a_solid_cylinder() -> None:
    data = _grain_config().model_dump()
    data["grain"]["core_diameter_m"] = 0.0
    _, inertia = MassProperties(MassPropertiesConfig.model_validate(data)).at(
        np.array([M_DRY + M_P0])
    )
    radius, length = 0.05, 0.6
    i_p = (
        M_P0 * radius**2 / 2.0,
        M_P0 * (3.0 * radius**2 + length**2) / 12.0,
        M_P0 * (3.0 * radius**2 + length**2) / 12.0,
    )
    assert inertia[0] == pytest.approx(_direct_sum(M_P0, i_p)[1])


def test_exactly_one_inertia_source_is_required() -> None:
    both = _explicit_config().model_dump()
    both["grain"] = GRAIN
    with pytest.raises(ValueError, match="exactly one"):
        MassPropertiesConfig.model_validate(both)
    neither = _explicit_config().model_dump()
    neither["propellant_inertia"] = None
    with pytest.raises(ValueError, match="exactly one"):
        MassPropertiesConfig.model_validate(neither)


def test_grain_core_must_be_inside_the_outer_wall() -> None:
    data = _grain_config().model_dump()
    data["grain"]["core_diameter_m"] = 0.1
    with pytest.raises(ValueError, match="core_diameter_m"):
        MassPropertiesConfig.model_validate(data)


def test_burning_the_grain_is_consistent_with_the_mass_state() -> None:
    # Core radius from the grain's own mass balance never exceeds the outer radius.
    props = MassProperties(_grain_config())
    _, inertia = props.at(np.linspace(M_DRY, M_DRY + M_P0, 50))
    assert np.all(np.isfinite(inertia))
    assert math.isfinite(float(inertia.sum()))
