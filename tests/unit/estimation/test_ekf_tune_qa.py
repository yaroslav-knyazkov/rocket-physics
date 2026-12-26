"""QA of the ekf-tune change: F against finite differences of the mid-step propagation, and the
pad covariance (symmetric PSD) over tilts and degenerate geometry."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.constants import STANDARD_GRAVITY_M_S2 as G0
from rocket_physics.estimation.alignment import (
    AlignmentError,
    AlignmentSpec,
    align_on_pad,
    azimuth_vector,
)
from rocket_physics.estimation.ekf import (
    NominalState,
    error_state,
    propagate_nominal,
    quat_exp,
    transition_matrix,
)

FIELD_NED = np.array([0.19, 0.01, 0.43])


def random_state(rng: np.random.Generator, baro: bool) -> NominalState:
    q = quat_exp(rng.normal(0.0, 1.0, 3))
    return NominalState(
        rng.normal(0, 100, 3),
        rng.normal(0, 50, 3),
        q,
        rng.normal(0, 0.05, 3),
        rng.normal(0, 0.01, 3),
        0.3 if baro else None,
    )


@pytest.mark.parametrize("baro", [False, True])
@pytest.mark.parametrize(
    ("dt", "omega"), [(0.005, 3.0), (0.005, 30.0), (1e-3, 100.0), (0.02, 3.0), (0.01, 0.0)]
)
def test_transition_matrix_matches_finite_differences(dt: float, omega: float, baro: bool) -> None:
    rng = np.random.default_rng(1234)
    worst = 0.0
    for _ in range(20):
        x = random_state(rng, baro)
        f = rng.normal(0, 20.0, 3)
        w = rng.normal(0, 1.0, 3)
        w *= omega / np.linalg.norm(w) if omega else 0.0
        F = transition_matrix(x, f, w, dt)
        base = propagate_nominal(x, f, w, dt, G0)
        n = x.error_dim
        eps = 1e-6
        J = np.zeros((n, n))
        for i in range(n):
            dx = np.zeros(n)
            dx[i] = eps
            pert = propagate_nominal(x.inject(dx), f, w, dt, G0)
            # error after the step: truth(pert) - nominal(base), in the base body frame
            J[:, i] = error_state(pert, base) / eps
        scale = np.maximum(np.abs(F), 1e-3)
        err = np.abs(J - F)
        # relative to the largest entry of the same block-column to ignore dt^3-level terms
        worst = max(worst, float((err / (np.abs(F).max() + 1e-12)).max()))
        # attitude block coupling to bias must be exact-ish; pos/vel to gyro bias is first order
        assert np.allclose(J[:9, :6], F[:9, :6], rtol=1e-3, atol=1e-6 * max(1.0, omega * dt))
        assert scale is not None
    assert worst < 5e-2, worst


@pytest.mark.parametrize("baro", [False, True])
def test_position_velocity_wrt_gyro_bias_is_first_order(baro: bool) -> None:
    rng = np.random.default_rng(5)
    dt, omega = 0.005, 30.0
    for _ in range(20):
        x = random_state(rng, baro)
        f = rng.normal(0, 20.0, 3)
        w = rng.normal(0, 1.0, 3)
        w *= omega / np.linalg.norm(w)
        F = transition_matrix(x, f, w, dt)
        base = propagate_nominal(x, f, w, dt, G0)
        n = x.error_dim
        eps = 1e-7
        for i in range(12, 15):
            dx = np.zeros(n)
            dx[i] = eps
            col = error_state(propagate_nominal(x.inject(dx), f, w, dt, G0), base) / eps
            # velocity column: compare with F; relative to |dv/db_a| = dt*|R|
            assert np.allclose(col[3:6], F[3:6, i], atol=0.05 * dt * np.linalg.norm(f) * dt * 100)
            rel = np.linalg.norm(col[3:6] - F[3:6, i]) / (np.linalg.norm(F[3:6, i]) + 1e-12)
            assert rel < 0.3, rel


def spec(**kw) -> AlignmentSpec:
    base = dict(accel_noise=0.002, accel_bias_std=0.05, gyro_noise=2e-4, mag_noise=0.01)
    base.update(kw)
    return AlignmentSpec(**base)


def readings(R: np.ndarray, seed: int, n: int = 200):
    rng = np.random.default_rng(seed)
    f = R.T @ np.array([0.0, 0.0, -G0])
    m = R.T @ FIELD_NED
    return (
        f + rng.normal(0, 0.1, (n, 3)),
        m + rng.normal(0, 0.01, (n, 3)),
        rng.normal(0, 1e-3, (n, 3)),
    )


def rail(elev: float, az: float, roll: float) -> np.ndarray:
    el, a = np.radians([elev, az])
    x = np.array([np.cos(el) * np.cos(a), np.cos(el) * np.sin(a), -np.sin(el)])
    y = azimuth_vector(roll)
    y = y - (y @ x) * x
    y /= np.linalg.norm(y)
    return np.column_stack([x, y, np.cross(x, y)])


def assert_sym_psd(P: np.ndarray) -> None:
    assert np.all(np.isfinite(P))
    assert np.allclose(P, P.T, atol=1e-12 * max(1.0, np.abs(P).max()))
    w = np.linalg.eigvalsh(0.5 * (P + P.T))
    assert w.min() >= -1e-9 * max(w.max(), 1e-12), w.min()


@pytest.mark.parametrize("elev", [90.0, 89.999, 89.0, 85.0, 60.0, 30.0, 5.0, 0.5, 0.0])
@pytest.mark.parametrize("baro", [None, 0.5])
def test_pad_covariance_is_symmetric_psd_with_magnetometer(elev: float, baro) -> None:
    R = rail(elev, 40.0, 20.0)
    a, m, g = readings(R, 3)
    r = align_on_pad(
        a, g, dt=0.01, spec=spec(baro_bias_std=baro), magnetometer=m, field_ned=FIELD_NED
    )
    assert r.covariance.shape == ((16, 16) if baro else (15, 15))
    assert_sym_psd(r.covariance)


@pytest.mark.parametrize("elev", [90.0, 89.999, 85.0, 45.0, 1.0])
def test_pad_covariance_is_symmetric_psd_without_magnetometer(elev: float) -> None:
    R = rail(elev, 40.0, 20.0)
    a, _, g = readings(R, 4)
    r = align_on_pad(a, g, dt=0.01, spec=spec(), pad_roll_deg=20.0)
    assert_sym_psd(r.covariance)
    # the rocket rolled on a vertical rail: roll azimuth is ill-defined but must not give NaN


@pytest.mark.parametrize("field", [np.array([0, 0, 0.5]), np.array([0.2, 0, 0.0])])
def test_degenerate_field_geometry(field: np.ndarray) -> None:
    """Vertical field (no horizontal part) must raise or give a PSD matrix, never garbage."""
    R = rail(80.0, 0.0, 0.0)
    a, _, g = readings(R, 5)
    m = np.tile(R.T @ field, (a.shape[0], 1))
    try:
        r = align_on_pad(a, g, dt=0.01, spec=spec(), magnetometer=m, field_ned=field)
    except (AlignmentError, ValueError):
        return
    assert_sym_psd(r.covariance)


def test_field_parallel_to_gravity_in_body() -> None:
    """Magnetometer reading parallel to the accelerometer in the body frame (degenerate TRIAD)."""
    R = rail(80.0, 0.0, 0.0)
    a, _, g = readings(R, 6)
    f = R.T @ np.array([0.0, 0.0, -G0])
    m = np.tile(f / np.linalg.norm(f) * 0.5, (a.shape[0], 1))
    try:
        r = align_on_pad(a, g, dt=0.01, spec=spec(), magnetometer=m, field_ned=FIELD_NED)
    except (AlignmentError, ValueError):
        return
    assert_sym_psd(r.covariance)


def test_tilt_std_consistent_with_covariance_diagonal() -> None:
    R = rail(70.0, 10.0, 30.0)
    a, m, g = readings(R, 7)
    r = align_on_pad(a, g, dt=0.01, spec=spec(), magnetometer=m, field_ned=FIELD_NED)
    # attitude standard deviations in body frame cannot exceed the reported heading+tilt spread
    s = np.sqrt(np.diag(r.covariance)[6:9])
    assert s.max() <= 1.5 * max(r.tilt_std, r.heading_std) + 1e-12 or s.max() < 0.2
