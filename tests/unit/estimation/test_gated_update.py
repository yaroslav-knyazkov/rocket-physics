"""The gated Kalman update: same algebra as `update`, plus the chi-square test on the innovation."""

from __future__ import annotations

import numpy as np
import pytest
from scipy.stats import chi2

from rocket_physics.estimation.kalman import Gaussian, gate_threshold, gated_update, update

P = np.array([[4.0, 1.0], [1.0, 2.0]])
H = np.array([[1.0, 0.0]])
R = np.array([[0.5]])


def test_accepted_update_matches_the_plain_update() -> None:
    nu = np.array([0.8])
    result = gated_update(P, nu, H, R, gate_probability=None)
    plain = update(Gaussian(np.zeros(2), P), nu, H, R)  # zero mean: x after update is K nu
    assert result.accepted
    np.testing.assert_allclose(result.correction, plain.mean, rtol=1e-12)
    np.testing.assert_allclose(result.cov, plain.cov, rtol=1e-12)


def test_nis_is_the_squared_mahalanobis_distance() -> None:
    nu = np.array([1.5])
    result = gated_update(P, nu, H, R)
    S = H @ P @ H.T + R
    assert result.nis == pytest.approx(float(nu @ np.linalg.solve(S, nu)))
    assert result.dof == 1


def test_gate_threshold_is_the_chi_square_quantile() -> None:
    assert gate_threshold(3, 1e-3) == pytest.approx(chi2.isf(1e-3, 3))
    assert gate_threshold(3, None) == float("inf")


def test_outlier_is_rejected_and_leaves_the_belief_untouched() -> None:
    result = gated_update(P, np.array([50.0]), H, R, gate_probability=1e-3)
    assert not result.accepted
    np.testing.assert_array_equal(result.correction, np.zeros(2))
    np.testing.assert_array_equal(result.cov, P)


def test_reading_just_inside_the_gate_is_used() -> None:
    S = (H @ P @ H.T + R)[0, 0]
    inside = np.sqrt(0.99 * gate_threshold(1, 1e-3) * S)
    assert gated_update(P, np.array([inside]), H, R).accepted
    outside = np.sqrt(1.01 * gate_threshold(1, 1e-3) * S)
    assert not gated_update(P, np.array([outside]), H, R).accepted


def test_joseph_form_keeps_the_covariance_symmetric_and_positive() -> None:
    result = gated_update(P, np.array([0.3]), H, np.array([[1e-12]]))
    assert np.allclose(result.cov, result.cov.T, atol=0, rtol=0)
    assert np.all(np.linalg.eigvalsh(result.cov) >= -1e-12)
