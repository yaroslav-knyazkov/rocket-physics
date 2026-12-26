"""Pad alignment: TRIAD on vertical and tilted rails, the no-magnetometer path, the covariance
against the observed spread, and the heading accuracy as the magnetometer noise grows."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.constants import STANDARD_GRAVITY_M_S2 as G0
from rocket_physics.estimation.alignment import (
    AlignmentError,
    AlignmentSpec,
    align_on_pad,
    azimuth_vector,
    dcm_to_quat,
    triad_attitude,
)
from rocket_physics.estimation.ekf import quat_conjugate, quat_log, quat_multiply, quat_to_dcm

FIELD_NED = np.array([0.19, 0.01, 0.43])  # mid-latitude: dip about 66 deg
DT = 0.01
N_PAD = 300


def rail_attitude(elevation_deg: float, azimuth_deg: float, roll_azimuth_deg: float) -> np.ndarray:
    """Body -> NED DCM of a rocket on a rail: x along the rail, y towards the compass azimuth
    `roll_azimuth_deg` (its horizontal projection), z completing the frame."""
    el, az = np.radians([elevation_deg, azimuth_deg])
    x = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el)])
    y = azimuth_vector(roll_azimuth_deg)
    y = y - (y @ x) * x
    y /= np.linalg.norm(y)
    return np.column_stack([x, y, np.cross(x, y)])


def pad_readings(
    R: np.ndarray, rng: np.random.Generator, accel_std: float, mag_std: float, gyro_std: float
):
    f = R.T @ np.array([0.0, 0.0, -G0])
    m = R.T @ FIELD_NED
    accel = f + rng.normal(0.0, accel_std, (N_PAD, 3))
    mag = m + rng.normal(0.0, mag_std, (N_PAD, 3))
    gyro = rng.normal(0.0, gyro_std, (N_PAD, 3))
    return accel, mag, gyro


def attitude_error_ned(q_est: np.ndarray, R_true: np.ndarray) -> np.ndarray:
    """Rotation vector from the estimate to the truth, in NED (x, y: tilt; z: heading)."""
    q_true = dcm_to_quat(R_true)
    body_error = quat_log(quat_multiply(quat_conjugate(q_est), q_true))
    return quat_to_dcm(q_est) @ body_error


SPEC = AlignmentSpec(
    accel_noise=0.002,
    accel_bias_std=0.05,
    gyro_noise=2e-4,
    gyro_bias_std=1e-3,
    mag_noise=0.01,
)


@pytest.mark.parametrize(
    "elevation_deg, azimuth_deg, roll_azimuth_deg",
    [
        (90.0, 0.0, 30.0),
        (90.0, 0.0, 200.0),
        (85.0, 40.0, 130.0),
        (60.0, 250.0, 10.0),
        (0.0, 10.0, 90.0),
    ],
)
def test_triad_noiseless_recovers_attitude_on_any_rail(
    elevation_deg, azimuth_deg, roll_azimuth_deg
):
    R = rail_attitude(elevation_deg, azimuth_deg, roll_azimuth_deg)
    q = triad_attitude(R.T @ np.array([0.0, 0.0, -G0]), R.T @ FIELD_NED, FIELD_NED)
    np.testing.assert_allclose(quat_to_dcm(q), R, atol=1e-12)


def test_dcm_to_quat_roundtrip_every_branch():
    rng = np.random.default_rng(3)
    for _ in range(200):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        R = quat_to_dcm(q)
        np.testing.assert_allclose(quat_to_dcm(dcm_to_quat(R)), R, atol=1e-12)
    for R in (
        np.eye(3),
        np.diag([1.0, -1.0, -1.0]),
        np.diag([-1.0, 1.0, -1.0]),
        np.diag([-1.0, -1.0, 1.0]),
    ):
        np.testing.assert_allclose(quat_to_dcm(dcm_to_quat(R)), R, atol=1e-12)


def test_vertical_rail_has_no_singularity_and_gives_noise_level_accuracy():
    rng = np.random.default_rng(1)
    R = rail_attitude(90.0, 0.0, 70.0)
    accel, mag, gyro = pad_readings(R, rng, SPEC.accel_noise / np.sqrt(DT), SPEC.mag_noise, 1e-3)
    result = align_on_pad(accel, gyro, dt=DT, spec=SPEC, magnetometer=mag, field_ned=FIELD_NED)
    error = attitude_error_ned(result.attitude, R)
    assert np.linalg.norm(error) < 5 * np.hypot(result.tilt_std, result.heading_std)
    assert np.isclose(np.linalg.norm(result.attitude), 1.0)


def test_tilted_rail_85_deg_gives_noise_level_accuracy():
    rng = np.random.default_rng(2)
    R = rail_attitude(85.0, 120.0, 30.0)
    accel, mag, gyro = pad_readings(R, rng, SPEC.accel_noise / np.sqrt(DT), SPEC.mag_noise, 1e-3)
    result = align_on_pad(accel, gyro, dt=DT, spec=SPEC, magnetometer=mag, field_ned=FIELD_NED)
    error = attitude_error_ned(result.attitude, R)
    assert np.linalg.norm(error) < 5 * np.hypot(result.tilt_std, result.heading_std)


def test_gyro_bias_is_the_mean_reading():
    rng = np.random.default_rng(4)
    R = rail_attitude(90.0, 0.0, 0.0)
    accel, mag, gyro = pad_readings(R, rng, 0.0, 0.0, 1e-3)
    gyro += np.array([1e-3, -2e-3, 3e-3])
    result = align_on_pad(accel, gyro, dt=DT, spec=SPEC, magnetometer=mag, field_ned=FIELD_NED)
    np.testing.assert_allclose(result.gyro_bias, gyro.mean(axis=0))
    assert result.covariance[12, 12] > 0.0


def test_covariance_matches_the_observed_spread():
    """Over many noisy alignments the NED tilt and heading spreads agree with the stated ones."""
    rng = np.random.default_rng(5)
    R = rail_attitude(90.0, 0.0, 0.0)
    spec = AlignmentSpec(
        accel_noise=0.02,
        accel_bias_std=0.0,
        gyro_noise=1e-4,
        mag_noise=0.05,
        declination_std_deg=0.0,
    )
    errors = []
    for _ in range(300):
        accel, mag, gyro = pad_readings(
            R, rng, spec.accel_noise / np.sqrt(DT), spec.mag_noise, 1e-3
        )
        result = align_on_pad(accel, gyro, dt=DT, spec=spec, magnetometer=mag, field_ned=FIELD_NED)
        errors.append(attitude_error_ned(result.attitude, R))
    spread = np.std(errors, axis=0)
    assert spread[0] == pytest.approx(result.tilt_std, rel=0.25)
    assert spread[1] == pytest.approx(result.tilt_std, rel=0.25)
    assert spread[2] == pytest.approx(result.heading_std, rel=0.25)


def test_tilt_error_and_accelerometer_bias_are_correlated_as_stated():
    """The alignment reads the tilt from the biased accelerometer, so its tilt error is the bias
    seen from the rocket: the covariance must carry that cross term (a diagonal one makes the
    filter optimistic once the thrust is not along gravity)."""
    rng = np.random.default_rng(11)
    R = rail_attitude(85.0, 40.0, 20.0)
    spec = AlignmentSpec(
        accel_noise=0.002,
        accel_bias_std=0.03,
        gyro_noise=1e-4,
        mag_noise=0.01,
        declination_std_deg=0.0,
    )
    cross, errors, biases = None, [], []
    for _ in range(600):
        bias = rng.normal(0.0, spec.accel_bias_std, 3)
        accel, mag, gyro = pad_readings(R, rng, spec.accel_noise / np.sqrt(DT), 0.01, 1e-3)
        accel += bias
        result = align_on_pad(accel, gyro, dt=DT, spec=spec, magnetometer=mag, field_ned=FIELD_NED)
        q_true = dcm_to_quat(R)
        errors.append(quat_log(quat_multiply(quat_conjugate(result.attitude), q_true)))
        biases.append(bias)  # the filter starts with a zero bias estimate: the error is the bias
        cross = result.covariance[6:9, 9:12]
    observed = np.array(errors).T @ np.array(biases) / len(errors)
    assert np.linalg.norm(cross) > 0.0
    assert np.linalg.norm(observed - cross) < 0.2 * np.linalg.norm(cross)


def test_heading_error_grows_with_magnetometer_noise():
    rng = np.random.default_rng(6)
    R = rail_attitude(90.0, 0.0, 45.0)
    rms = []
    for mag_std in (0.005, 0.02, 0.08):
        spec = AlignmentSpec(
            accel_noise=0.002,
            accel_bias_std=0.0,
            gyro_noise=1e-4,
            mag_noise=mag_std,
            declination_std_deg=0.0,
        )
        heading_errors = []
        for _ in range(100):
            accel, mag, gyro = pad_readings(R, rng, 0.002, mag_std, 1e-3)  # tilt error negligible
            result = align_on_pad(
                accel, gyro, dt=DT, spec=spec, magnetometer=mag, field_ned=FIELD_NED
            )
            heading_errors.append(attitude_error_ned(result.attitude, R)[2])
        rms.append(float(np.sqrt(np.mean(np.square(heading_errors)))))
    assert rms[0] < rms[1] < rms[2]
    assert rms[2] / rms[0] == pytest.approx(16.0, rel=0.3)  # linear in the noise


def test_covariance_is_symmetric_positive_definite_and_sized_for_the_baro_bias():
    rng = np.random.default_rng(8)
    R = rail_attitude(88.0, 10.0, 20.0)
    accel, mag, gyro = pad_readings(R, rng, 0.2, 0.01, 1e-3)
    for baro_std, size in ((None, 15), (3.0, 16)):
        spec = AlignmentSpec(
            accel_noise=0.002,
            accel_bias_std=0.05,
            gyro_noise=1e-4,
            mag_noise=0.01,
            baro_bias_std=baro_std,
        )
        result = align_on_pad(accel, gyro, dt=DT, spec=spec, magnetometer=mag, field_ned=FIELD_NED)
        P = result.covariance
        assert P.shape == (size, size)
        np.testing.assert_allclose(P, P.T, atol=1e-15)
        assert np.all(np.linalg.eigvalsh(P) > 0.0)


@pytest.mark.parametrize("elevation_deg", [90.0, 84.0])
def test_without_magnetometer_the_pad_roll_fixes_the_heading(elevation_deg):
    rng = np.random.default_rng(9)
    R = rail_attitude(elevation_deg, 33.0, 75.0)
    accel, _, gyro = pad_readings(R, rng, 0.2, 0.0, 1e-3)
    result = align_on_pad(accel, gyro, dt=DT, spec=SPEC, pad_roll_deg=75.0)
    error = attitude_error_ned(result.attitude, R)
    assert np.linalg.norm(error) < 5 * np.hypot(result.tilt_std, 1e-3)
    assert result.heading_std == pytest.approx(np.radians(SPEC.pad_roll_std_deg))


def test_inputs_that_cannot_give_a_heading_are_rejected_with_a_reason():
    f = np.array([0.0, 0.0, G0])
    with pytest.raises(AlignmentError, match="parallel to gravity"):
        triad_attitude(f, np.array([0.0, 0.0, 0.5]), FIELD_NED)  # body reference along f
    with pytest.raises(AlignmentError, match="the field is parallel"):
        triad_attitude(f, np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 0.5]))  # field at the pole
    with pytest.raises(AlignmentError, match="no specific force"):
        triad_attitude(np.zeros(3), np.array([1.0, 0.0, 0.0]), FIELD_NED)
    accel = np.tile(f, (5, 1))
    with pytest.raises(ValueError, match="magnetometer or"):
        align_on_pad(accel, np.zeros((5, 3)), dt=DT, spec=SPEC)
    with pytest.raises(ValueError, match="field_ned"):
        align_on_pad(accel, np.zeros((5, 3)), dt=DT, spec=SPEC, magnetometer=accel)
