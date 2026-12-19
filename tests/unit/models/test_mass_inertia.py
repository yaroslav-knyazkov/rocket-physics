"""models/mass/inertia.py: moment of inertia of the rocket over time (mass.tex, Moment of inertia).

Checked against a direct parallel-axis sum about the combined centre of mass, which does not use
the reduced-mass shortcut the module implements.
"""

import numpy as np
import pytest

from rocket_physics.models.mass.inertia import (
    diagonal_tensor,
    inertia_tensor,
    pitch_inertia,
    reduced_mass,
)

M_S, X_S, I_S = 8.0, 1.2, 0.9  # inert part: mass, station, own pitch inertia
M_P, X_P, I_P = 2.5, 1.8, 0.05  # propellant at ignition


def _x_m(m_prop: np.ndarray) -> np.ndarray:
    return (M_S * X_S + m_prop * X_P) / (M_S + m_prop)


def _direct_pitch(m_prop: np.ndarray, i_prop: np.ndarray) -> np.ndarray:
    x_m = _x_m(m_prop)
    return I_S + M_S * (X_S - x_m) ** 2 + i_prop + m_prop * (X_P - x_m) ** 2


def test_reduced_mass_is_the_product_over_the_sum() -> None:
    assert reduced_mass(8.0, 2.0) == pytest.approx(16.0 / 10.0)


def test_reduced_mass_of_nothing_is_zero() -> None:
    assert reduced_mass(0.0, 0.0) == 0.0
    np.testing.assert_array_equal(reduced_mass(0.0, np.array([0.0, 1.0])), [0.0, 0.0])


def test_reduced_mass_is_zero_without_propellant_and_below_either_mass() -> None:
    assert reduced_mass(8.0, 0.0) == 0.0
    mu = reduced_mass(8.0, 2.5)
    assert mu < 2.5 < 8.0


def test_pitch_inertia_matches_the_direct_parallel_axis_sum_over_a_burn() -> None:
    m_prop = np.linspace(M_P, 0.0, 11)
    i_prop = I_P * m_prop / M_P  # any smooth law will do for the check
    result = pitch_inertia(M_S, m_prop, I_S, i_prop, X_S, X_P)
    np.testing.assert_allclose(result, _direct_pitch(m_prop, i_prop), rtol=1e-12)


def test_pitch_inertia_without_propellant_is_the_inert_value() -> None:
    assert pitch_inertia(M_S, 0.0, I_S, 0.0, X_S, X_P) == I_S


def test_pitch_inertia_with_both_parts_at_one_station_is_the_plain_sum() -> None:
    assert pitch_inertia(M_S, M_P, I_S, I_P, 1.5, 1.5) == pytest.approx(I_S + I_P)


def test_pitch_inertia_accepts_a_moving_propellant_station() -> None:
    m_prop = np.array([2.5, 1.0])
    x_prop = np.array([1.8, 1.6])
    result = pitch_inertia(M_S, m_prop, I_S, 0.0, X_S, x_prop)
    mu = M_S * m_prop / (M_S + m_prop)
    np.testing.assert_allclose(result, I_S + mu * (x_prop - X_S) ** 2)


def _two_point_masses(d: np.ndarray, m_prop: float) -> np.ndarray:
    """Tensor of two point masses about their common centre, summed from the definition."""
    centre = m_prop * d / (M_S + m_prop)
    total = np.zeros((3, 3))
    for mass, r in ((M_S, -centre), (m_prop, d - centre)):
        total += mass * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    return total


def test_tensor_of_two_point_masses_matches_the_definition_for_an_oblique_offset() -> None:
    d = np.array([0.6, 0.02, -0.03])
    result = inertia_tensor(M_S, M_P, np.zeros((3, 3)), np.zeros((3, 3)), d)
    np.testing.assert_allclose(result, _two_point_masses(d, M_P), atol=1e-12)


def test_tensor_with_an_offset_on_the_body_axis_adds_nothing_to_roll() -> None:
    d = np.array([X_P - X_S, 0.0, 0.0])
    i_s = diagonal_tensor(0.01, I_S, I_S)
    i_prop = diagonal_tensor(0.002, I_P, I_P)
    result = inertia_tensor(M_S, M_P, i_s, i_prop, d)
    mu = reduced_mass(M_S, M_P)
    assert result[0, 0] == pytest.approx(0.01 + 0.002)
    assert result[1, 1] == pytest.approx(pitch_inertia(M_S, M_P, I_S, I_P, X_S, X_P))
    assert result[2, 2] == pytest.approx(I_S + I_P + mu * (X_P - X_S) ** 2)
    assert result[0, 1] == result[1, 2] == 0.0


def test_tensor_without_propellant_is_the_inert_tensor() -> None:
    i_s = diagonal_tensor(0.01, I_S, I_S)
    result = inertia_tensor(M_S, 0.0, i_s, np.zeros((3, 3)), np.array([0.5, 0.0, 0.0]))
    np.testing.assert_array_equal(result, i_s)


def test_tensor_over_time_has_a_leading_time_axis_and_stays_symmetric() -> None:
    m_prop = np.linspace(M_P, 0.0, 5)
    i_prop = np.stack([diagonal_tensor(0.002, I_P, I_P) * f for f in m_prop / M_P])
    result = inertia_tensor(
        M_S, m_prop, diagonal_tensor(0.01, I_S, I_S), i_prop, np.array([0.6, 0.02, 0.0])
    )
    assert result.shape == (5, 3, 3)
    np.testing.assert_allclose(result, np.swapaxes(result, -1, -2))
    assert np.all(np.linalg.eigvalsh(result) > 0.0)


def test_tensor_pitch_entry_agrees_with_the_scalar_pitch_formula() -> None:
    m_prop = np.array([2.5, 1.0, 0.0])
    d = np.array([X_P - X_S, 0.0, 0.0])
    i_prop = np.stack([diagonal_tensor(0.002, I_P, I_P)] * 3)
    tensor = inertia_tensor(M_S, m_prop, diagonal_tensor(0.01, I_S, I_S), i_prop, d)
    scalar = pitch_inertia(M_S, m_prop, I_S, I_P, X_S, X_P)
    np.testing.assert_allclose(tensor[:, 1, 1], scalar)
