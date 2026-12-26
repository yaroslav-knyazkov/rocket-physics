"""Pad alignment: the filter's starting attitude, gyro bias and covariance from readings at rest.

On the pad the accelerometer reads the reaction to gravity (it points up) and the magnetometer
reads the local field. The two directions fix the attitude with the TRIAD method (Shuster and Oh
1981), gravity being the primary vector:

    body:  t1 = unit(f),   t2 = unit(f x m),   t3 = t1 x t2
    NED:   T1 = (0, 0, -1), T2 = unit(T1 x m_ned), T3 = T1 x T2
    R0 = [T1 T2 T3] [t1 t2 t3]'            (v_ned = R0 v_body)

TRIAD is used instead of the roll/pitch-from-gravity Euler formulas on purpose: a rocket on a
near-vertical rail sits exactly where those formulas are singular. One magnetometer vector cannot
fix the turn about the field; gravity is the second vector that does.

Without a magnetometer the second vector is the direction the rocket was put on the rail: the
compass azimuth of the body y axis (its right side), `pad_roll_deg`. Only its horizontal
direction is used, so it works for a vertical rail too.

The covariance comes from the averaging statistics: the tilt from the accelerometer noise and bias
(they cannot be told apart at rest), the heading from the magnetometer noise, the declination
uncertainty and the tilt error that leaks into it.

Implements: eq:estimation:triad
Implements: eq:estimation:pad-covariance
Docs: dev/docs/latex/control/estimation.tex.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from rocket_physics.estimation.ekf import (
    ACCEL_BIAS,
    ATT,
    diagonal_covariance,
    quat_conjugate,
    quat_log,
    quat_multiply,
    quat_to_dcm,
)

_MIN_SIN = 1e-3  # two vectors closer than this to parallel cannot fix the heading


class AlignmentError(ValueError):
    """The pad readings cannot give an attitude (no gravity, or the heading vector is vertical)."""


@dataclass(frozen=True)
class AlignmentSpec:
    """The sensor numbers the alignment needs. Noise densities as in `EkfNoise`."""

    accel_noise: float  # N_a, m/s^2 per sqrt(Hz)
    accel_bias_std: float  # m/s^2: the bias is the same error on every sample
    gyro_noise: float  # N_g, rad/s per sqrt(Hz)
    gyro_bias_std: float = 0.0  # rad/s: drift on top of the averaging noise
    mag_noise: float = 0.0  # per-sample noise of the magnetometer, in field units
    declination_std_deg: float = 1.0  # how well the field direction in `field_ned` is known
    pad_roll_std_deg: float = 5.0  # how well the rocket was put on the rail (no magnetometer)
    position_std: float = 1.0  # pad survey, m
    velocity_std: float = 0.05  # m/s (the pad is at rest, but never exactly)
    baro_bias_std: float | None = None  # given: the covariance is 16x16


@dataclass(frozen=True)
class PadAlignment:
    """What the filter starts from."""

    attitude: np.ndarray  # (4,) body -> NED, scalar first
    gyro_bias: np.ndarray  # (3,) rad/s
    covariance: np.ndarray  # 15x15 (16x16 with a barometer bias), error-state order
    tilt_std: float  # rad, about the horizontal axes
    heading_std: float  # rad, about Down


def dcm_to_quat(R: np.ndarray) -> np.ndarray:
    """The unit quaternion (w, x, y, z), w >= 0, of a rotation matrix (Shepperd's method)."""
    trace = float(np.trace(R))
    diagonal = np.diag(R)
    k = int(np.argmax(np.append(diagonal, trace)))
    if k == 3:  # the trace is the largest: w is the safest to compute first
        s = 2.0 * np.sqrt(1.0 + trace)
        q = np.array(
            [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
        )
    else:
        i, j, m = k, (k + 1) % 3, (k + 2) % 3
        s = 2.0 * np.sqrt(1.0 + R[i, i] - R[j, j] - R[m, m])
        q = np.zeros(4)
        q[1 + i] = 0.25 * s
        q[0] = (R[m, j] - R[j, m]) / s
        q[1 + j] = (R[j, i] + R[i, j]) / s
        q[1 + m] = (R[m, i] + R[i, m]) / s
    q /= np.linalg.norm(q)
    return q if q[0] >= 0.0 else -q


def _triad_frame(up: np.ndarray, reference: np.ndarray, what: str) -> np.ndarray:
    """Columns `(t1, t2, t3)` for the primary `up` and the secondary `reference`."""
    cross = np.cross(up, reference)
    sin = np.linalg.norm(cross) / (np.linalg.norm(up) * np.linalg.norm(reference))
    if sin < _MIN_SIN:
        raise AlignmentError(
            f"{what} is parallel to gravity on the pad, so it gives no heading "
            f"(angle between them {np.degrees(np.arcsin(sin)):.3f} deg)"
        )
    t1 = up / np.linalg.norm(up)
    t2 = cross / np.linalg.norm(cross)
    return np.column_stack([t1, t2, np.cross(t1, t2)])


def triad_attitude(
    accel_mean: np.ndarray, reference_body: np.ndarray, reference_ned: np.ndarray
) -> np.ndarray:
    """Attitude quaternion (body -> NED) from gravity and one more vector seen in both frames.

    `accel_mean` is the mean specific force at rest (it points up). `reference_body` is the second
    vector in the body frame (the magnetometer reading) and `reference_ned` the same vector in NED.
    """
    f = np.asarray(accel_mean, dtype=float)
    if np.linalg.norm(f) < 1e-6:
        raise AlignmentError("the accelerometer reads no specific force on the pad")
    body = _triad_frame(f, np.asarray(reference_body, dtype=float), "the reference vector")
    ned = _triad_frame(
        np.array([0.0, 0.0, -1.0]), np.asarray(reference_ned, dtype=float), "the field"
    )
    return dcm_to_quat(ned @ body.T)


def azimuth_vector(azimuth_deg: float) -> np.ndarray:
    """A horizontal NED vector at the compass azimuth (0 north, 90 east)."""
    a = np.radians(azimuth_deg)
    return np.array([np.cos(a), np.sin(a), 0.0])


def _attitude_response(
    attitude: np.ndarray, attitude_for: Callable[[np.ndarray], np.ndarray], x: np.ndarray
) -> np.ndarray:
    """`J` (3x3): the body-frame rotation vector `log(q^-1 q')` of the attitude `attitude_for(x)`
    for a unit change of the 3-vector `x`, by central differences."""
    eps = 1e-6 * float(np.linalg.norm(x))
    J = np.zeros((3, 3))
    for i in range(3):
        step = np.zeros(3)
        step[i] = eps
        plus = quat_log(quat_multiply(quat_conjugate(attitude), attitude_for(x + step)))
        minus = quat_log(quat_multiply(quat_conjugate(attitude), attitude_for(x - step)))
        J[:, i] = (plus - minus) / (2.0 * eps)
    return J


def align_on_pad(
    accel: np.ndarray,
    gyro: np.ndarray,
    *,
    dt: float,
    spec: AlignmentSpec,
    magnetometer: np.ndarray | None = None,
    field_ned: np.ndarray | None = None,
    pad_roll_deg: float | None = None,
) -> PadAlignment:
    """Align on the pad from `N` readings at rest (arrays of shape `(N, 3)`, sample time `dt`).

    With a magnetometer, pass `magnetometer` (shape `(N, 3)`) and `field_ned`. Without one, pass
    `pad_roll_deg`, the compass azimuth of the body y axis (right side of the rocket).
    """
    accel = np.atleast_2d(np.asarray(accel, dtype=float))
    gyro = np.atleast_2d(np.asarray(gyro, dtype=float))
    n = accel.shape[0]
    if n < 2 or gyro.shape[0] != n:
        raise ValueError("alignment needs at least 2 accelerometer and as many gyro samples")
    f_mean = accel.mean(axis=0)
    gyro_bias = gyro.mean(axis=0)  # Earth rate (7e-5 rad/s) is below the gyro noise: neglected

    m_mean = np.array([0.0, 1.0, 0.0])  # the second body vector: the magnetometer, or body y
    field = azimuth_vector(pad_roll_deg or 0.0)  # and the same vector in NED
    if magnetometer is not None:
        if field_ned is None:
            raise ValueError("a magnetometer needs the field direction `field_ned`")
        field = np.asarray(field_ned, dtype=float)
        m_mean = np.atleast_2d(np.asarray(magnetometer, dtype=float)).mean(axis=0)
        attitude = triad_attitude(f_mean, m_mean, field)
        horizontal = float(np.hypot(field[0], field[1]))
        tan_dip = abs(field[2]) / horizontal if horizontal > 0.0 else float("inf")
        heading_noise = spec.mag_noise / np.sqrt(n) / horizontal
        heading_prior = np.radians(spec.declination_std_deg)
        mag_per_mean = spec.mag_noise / np.sqrt(n)  # spread of the mean magnetometer reading
    elif pad_roll_deg is not None:
        attitude = triad_attitude(f_mean, m_mean, field)
        heading_noise, tan_dip = 0.0, 0.0
        heading_prior = np.radians(spec.pad_roll_std_deg)
        mag_per_mean = 0.0
    else:
        raise ValueError("alignment needs a magnetometer or `pad_roll_deg`")

    g = float(np.linalg.norm(f_mean))
    accel_sample_std = spec.accel_noise / np.sqrt(dt)
    tilt = float(np.sqrt(spec.accel_bias_std**2 + accel_sample_std**2 / n) / g)
    heading = float(np.sqrt(heading_noise**2 + heading_prior**2 + (tan_dip * tilt) ** 2))

    gyro_sample_std = spec.gyro_noise / np.sqrt(dt)
    gyro_bias_std = float(np.sqrt(gyro_sample_std**2 / n + spec.gyro_bias_std**2))

    P = diagonal_covariance(
        spec.position_std,
        spec.velocity_std,
        0.0,
        spec.accel_bias_std,
        gyro_bias_std,
        spec.baro_bias_std,
    )
    # The attitude error is a linear function of the errors of the mean readings (body frame):
    #   d theta = -J_f (b + n_f) - J_m n_m + (heading prior about Down),
    # `b` the accelerometer bias (the filter starts at zero: its error is the bias itself),
    # `n_f`, `n_m` the noise of the means. So the tilt error *is* the bias seen from the rocket and
    # they are correlated; a diagonal start would let the filter treat them as independent and
    # be optimistic once the thrust is not along gravity. `J` by central differences of TRIAD.
    J_f = _attitude_response(attitude, lambda f: triad_attitude(f, m_mean, field), f_mean)
    J_m = (
        _attitude_response(attitude, lambda m: triad_attitude(f_mean, m, field), m_mean)
        if mag_per_mean > 0.0
        else np.zeros((3, 3))
    )
    down_body = quat_to_dcm(attitude).T @ np.array([0.0, 0.0, 1.0])
    accel_var = spec.accel_bias_std**2 + accel_sample_std**2 / n
    P[ATT, ATT] = (
        accel_var * J_f @ J_f.T
        + mag_per_mean**2 * J_m @ J_m.T
        + heading_prior**2 * np.outer(down_body, down_body)
    )
    P[ATT, ACCEL_BIAS] = -(spec.accel_bias_std**2) * J_f
    P[ACCEL_BIAS, ATT] = P[ATT, ACCEL_BIAS].T
    return PadAlignment(attitude, gyro_bias, P, tilt, heading)


__all__ = [
    "AlignmentError",
    "AlignmentSpec",
    "PadAlignment",
    "align_on_pad",
    "azimuth_vector",
    "dcm_to_quat",
    "triad_attitude",
]
