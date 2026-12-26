"""Error-state (multiplicative) extended Kalman filter for the full navigation state.

The filter navigates the **IMU point**: the accelerometer and the gyroscope drive the prediction,
and the barometer, GPS, magnetometer and zero-velocity updates correct it. Nothing here knows the
rocket's thrust, drag or mass, so the filter stays valid in every flight phase and for 3DOF as for
6DOF. Frames: NED world (x north, y east, z down), body x forward, y right, z down.

    nominal  x  = (p, v, q, b_a, b_g [, b_h])     q turns body vectors into NED, scalar first
    error   dx  = (dp, dv, dtheta, db_a, db_g [, db_h])      true = nominal + dx, and
                                                             q_true = q (x) Exp(dtheta)

Prediction over a step `dt` with readings `f~` (specific force), `w~` (angular rate) held constant:

    f = f~ - b_a,  w = w~ - b_g,  a = R f + g
    p += v dt + a dt^2/2,   v += a dt,   q = q (x) Exp(w dt)

    dp' = dp + dv dt - R [f]x dtheta dt^2/2 - R db_a dt^2/2
    dv' = dv - R [f]x dtheta dt - R db_a dt
    dtheta' = Exp(w dt)' dtheta - db_g dt          P' = F P F' + Q

An update corrects the error state with `dx = K nu`, adds it to the nominal state (the attitude
through the quaternion product), and resets the error to zero: `P = G P G'` with
`G = blockdiag(I, I, I - [dtheta/2]x, I, I)` (Sola 2017, section 7.2). The innovation is tested
against a chi-square gate first (`kalman.gated_update`).

The class is pure: drive it by hand with `predict`, `update_*`, `estimate`, or run it inside a
loop. `snapshot` / `restore` save and set the whole filter state, which is what a delayed-fix
replay needs.

Implements: eq:estimation:ekf-predict
Implements: eq:estimation:ekf-error
Implements: eq:estimation:ekf-q
Implements: eq:estimation:ekf-update
Implements: eq:estimation:liftoff
Implements: eq:estimation:liftoff-relative
Implements: eq:estimation:gps-replay
Docs: dev/docs/latex/control/estimation.tex.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
from enum import Enum

import numpy as np

from rocket_physics.constants import STANDARD_GRAVITY_M_S2
from rocket_physics.estimation.kalman import gated_update
from rocket_physics.estimation.vertical import VerticalEstimate

# ----------------------------------------------------------------------------------------------
# Error-state layout
# ----------------------------------------------------------------------------------------------

POS = slice(0, 3)
VEL = slice(3, 6)
ATT = slice(6, 9)
ACCEL_BIAS = slice(9, 12)
GYRO_BIAS = slice(12, 15)
BARO_BIAS = 15

ERROR_STATE_NAMES: tuple[str, ...] = (
    "position_n",
    "position_e",
    "position_d",
    "velocity_n",
    "velocity_e",
    "velocity_d",
    "attitude_x",
    "attitude_y",
    "attitude_z",
    "accel_bias_x",
    "accel_bias_y",
    "accel_bias_z",
    "gyro_bias_x",
    "gyro_bias_y",
    "gyro_bias_z",
    "baro_bias",
)

# ----------------------------------------------------------------------------------------------
# Small rotation toolbox (quaternions are (w, x, y, z), body -> NED)
# ----------------------------------------------------------------------------------------------


def skew(v: np.ndarray) -> np.ndarray:
    """The matrix `[v]x` with `[v]x u = v x u`."""
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def quat_multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ]
    )


def quat_conjugate(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def quat_exp(phi: np.ndarray) -> np.ndarray:
    """The quaternion of a rotation vector `phi`: `(cos(|phi|/2), sin(|phi|/2) phi/|phi|)`."""
    angle = float(np.linalg.norm(phi))
    if angle < 1e-9:
        return np.concatenate(([1.0], 0.5 * phi))  # first order, re-normalised by the caller
    return np.concatenate(([np.cos(angle / 2)], np.sin(angle / 2) * phi / angle))


def quat_log(q: np.ndarray) -> np.ndarray:
    """The rotation vector of a unit quaternion (the inverse of `quat_exp`)."""
    if q[0] < 0.0:
        q = -q  # the same rotation, the short way round
    vector_norm = float(np.linalg.norm(q[1:]))
    if vector_norm < 1e-12:
        return 2.0 * q[1:]
    return 2.0 * np.arctan2(vector_norm, q[0]) * q[1:] / vector_norm


def quat_to_dcm(q: np.ndarray) -> np.ndarray:
    """`R` with `v_ned = R v_body`."""
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def rotation_matrix(phi: np.ndarray) -> np.ndarray:
    """`Exp(phi)` as a matrix (Rodrigues)."""
    q = quat_exp(phi)
    return quat_to_dcm(q / np.linalg.norm(q))


# ----------------------------------------------------------------------------------------------
# Nominal state, its error, and the prediction
# ----------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class NominalState:
    """The filter's best guess of the state, before the error state is folded in."""

    position: np.ndarray  # (3,) NED, IMU point
    velocity: np.ndarray  # (3,)
    attitude: np.ndarray  # (4,) body -> NED
    accel_bias: np.ndarray  # (3,)
    gyro_bias: np.ndarray  # (3,)
    baro_bias: float | None = None  # None: the barometer bias is not estimated

    @property
    def error_dim(self) -> int:
        return 15 if self.baro_bias is None else 16

    @property
    def dcm(self) -> np.ndarray:
        return quat_to_dcm(self.attitude)

    def inject(self, dx: np.ndarray) -> NominalState:
        """Add an error-state correction: `p += dp, ..., q = q (x) Exp(dtheta)`."""
        q = quat_multiply(self.attitude, quat_exp(dx[ATT]))
        baro = None if self.baro_bias is None else self.baro_bias + float(dx[BARO_BIAS])
        return NominalState(
            self.position + dx[POS],
            self.velocity + dx[VEL],
            q / np.linalg.norm(q),
            self.accel_bias + dx[ACCEL_BIAS],
            self.gyro_bias + dx[GYRO_BIAS],
            baro,
        )


def error_state(truth: NominalState, estimate: NominalState) -> np.ndarray:
    """The `dx` that takes `estimate` to `truth` (the inverse of `inject`), for analysis."""
    dtheta = quat_log(quat_multiply(quat_conjugate(estimate.attitude), truth.attitude))
    parts = [
        truth.position - estimate.position,
        truth.velocity - estimate.velocity,
        dtheta,
        truth.accel_bias - estimate.accel_bias,
        truth.gyro_bias - estimate.gyro_bias,
    ]
    if estimate.baro_bias is not None and truth.baro_bias is not None:
        parts.append(np.array([truth.baro_bias - estimate.baro_bias]))
    return np.concatenate(parts)


def propagate_nominal(
    x: NominalState,
    specific_force: np.ndarray,
    angular_rate: np.ndarray,
    dt: float,
    gravity: float,
) -> NominalState:
    """One prediction step of the nominal state from the raw readings. The specific force is
    rotated with the attitude half way through the step (`R Exp(w dt/2)`): the body turns inside
    the step, and the attitude at its start would lag by half a step (a first-order velocity
    error that does not average out while the body spins).

    Implements: eq:estimation:midpoint-strapdown
    """
    f = specific_force - x.accel_bias
    w = angular_rate - x.gyro_bias
    acceleration = x.dcm @ (rotation_matrix(0.5 * w * dt) @ f) + np.array([0.0, 0.0, gravity])
    q = quat_multiply(x.attitude, quat_exp(w * dt))
    return replace(
        x,
        position=x.position + x.velocity * dt + 0.5 * acceleration * dt**2,
        velocity=x.velocity + acceleration * dt,
        attitude=q / np.linalg.norm(q),
    )


def transition_matrix(
    x: NominalState, specific_force: np.ndarray, angular_rate: np.ndarray, dt: float
) -> np.ndarray:
    """`F` of the error state over one step. It is `I + A dt` with the rotation of the attitude
    error taken exactly and the `dt^2/2` terms of the position kept, so it matches the discrete
    `propagate_nominal` to second order in `dt`."""
    f = specific_force - x.accel_bias
    w = angular_rate - x.gyro_bias
    R = x.dcm
    n = x.error_dim
    F = np.eye(n)
    half_turn = rotation_matrix(0.5 * w * dt)  # attitude change to the middle of the step
    R_mid = R @ half_turn
    R_skew_f = R @ skew(half_turn @ f)  # d(R_mid f)/d(attitude error at the start of the step)
    R_skew_f_gyro = 0.5 * dt * (R @ skew(f))  # d(R_mid f)/d(gyro bias), first order in dt
    F[POS, VEL] = np.eye(3) * dt
    F[POS, ATT] = -0.5 * R_skew_f * dt**2
    F[POS, ACCEL_BIAS] = -0.5 * R_mid * dt**2
    F[POS, GYRO_BIAS] = 0.5 * R_skew_f_gyro * dt**2
    F[VEL, ATT] = -R_skew_f * dt
    F[VEL, ACCEL_BIAS] = -R_mid * dt
    F[VEL, GYRO_BIAS] = R_skew_f_gyro * dt
    F[ATT, ATT] = rotation_matrix(w * dt).T
    F[ATT, GYRO_BIAS] = -np.eye(3) * dt
    return F


# ----------------------------------------------------------------------------------------------
# Measurement models: `h(x)` and its Jacobian `H` with respect to the error state
# ----------------------------------------------------------------------------------------------


def baro_model(x: NominalState) -> tuple[np.ndarray, np.ndarray]:
    """Height above the pad: `h = -p_D (+ b_h)`."""
    H = np.zeros((1, x.error_dim))
    H[0, 2] = -1.0
    bias = 0.0
    if x.baro_bias is not None:
        H[0, BARO_BIAS] = 1.0
        bias = x.baro_bias
    return np.array([-x.position[2] + bias]), H


def gps_position_model(x: NominalState, lever: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Antenna position `h = p + R l`, `l` = IMU -> antenna in the body frame."""
    R = x.dcm
    H = np.zeros((3, x.error_dim))
    H[:, POS] = np.eye(3)
    H[:, ATT] = -R @ skew(lever)
    return x.position + R @ lever, H


def gps_velocity_model(
    x: NominalState, lever: np.ndarray, body_rate: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Antenna velocity `h = v + R (w x l)`, `w` the bias-corrected body rate."""
    R = x.dcm
    H = np.zeros((3, x.error_dim))
    H[:, VEL] = np.eye(3)
    H[:, ATT] = -R @ skew(np.cross(body_rate, lever))
    H[:, GYRO_BIAS] = R @ skew(lever)
    return x.velocity + R @ np.cross(body_rate, lever), H


def magnetometer_model(x: NominalState, field_ned: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Field in the body frame: `h = R' m`."""
    predicted = x.dcm.T @ field_ned
    H = np.zeros((3, x.error_dim))
    H[:, ATT] = skew(predicted)
    return predicted, H


def zero_velocity_model(x: NominalState) -> tuple[np.ndarray, np.ndarray]:
    """On the pad the IMU point does not move: `h = v`."""
    H = np.zeros((3, x.error_dim))
    H[:, VEL] = np.eye(3)
    return x.velocity.copy(), H


# ----------------------------------------------------------------------------------------------
# What the filter is given and what it hands out
# ----------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class EkfNoise:
    """Process-noise densities as plain numbers; the sensor specs are turned into these elsewhere.

    The white readings noise and the bias walks become random walks of the error state:
    `Q_dv = N_a^2 dt`, `Q_dtheta = N_g^2 dt`, `Q_db = K^2 dt`. A Gauss-Markov bias is covered by a
    random walk of the same power, `K^2 = K_rw^2 + 2 sigma_gm^2 / tau`.

    `scale` multiplies the diagonal of `Q` per error-state component (length 15 or 16, default 1):
    the tuning knob that covers the errors the filter does not estimate (scale factor,
    misalignment, quantisation).
    """

    accel_noise: float  # N_a, m/s^2 per sqrt(Hz)
    gyro_noise: float  # N_g, rad/s per sqrt(Hz)
    accel_bias_walk: float  # K_a, m/s^2 per sqrt(s)
    gyro_bias_walk: float  # K_g, rad/s per sqrt(s)
    baro_bias_walk: float = 0.0  # m per sqrt(s)
    scale: np.ndarray | None = None

    def covariance(self, dt: float, error_dim: int) -> np.ndarray:
        """`Q` over a step `dt` (diagonal; the position has none: it only integrates)."""
        q = np.zeros(error_dim)
        q[VEL] = self.accel_noise**2 * dt
        q[ATT] = self.gyro_noise**2 * dt
        q[ACCEL_BIAS] = self.accel_bias_walk**2 * dt
        q[GYRO_BIAS] = self.gyro_bias_walk**2 * dt
        if error_dim == 16:
            q[BARO_BIAS] = self.baro_bias_walk**2 * dt
        if self.scale is not None:
            q = q * np.asarray(self.scale, dtype=float)
        return np.diag(q)


def diagonal_covariance(
    position_std: float,
    velocity_std: float,
    attitude_std: float,
    accel_bias_std: float,
    gyro_bias_std: float,
    baro_bias_std: float | None = None,
) -> np.ndarray:
    """A starting `P` with one spread per block (15x15, or 16x16 with a barometer bias)."""
    stds = [position_std] * 3 + [velocity_std] * 3 + [attitude_std] * 3
    stds += [accel_bias_std] * 3 + [gyro_bias_std] * 3
    if baro_bias_std is not None:
        stds.append(baro_bias_std)
    return np.diag(np.square(stds))


@dataclass(frozen=True)
class InnovationStats:
    """The last reading of one sensor: how far from the prediction and whether it was used."""

    innovation: np.ndarray
    covariance: np.ndarray  # S
    nis: float  # d^2
    dof: int
    accepted: bool


@dataclass(frozen=True)
class NavEstimate:
    """All a controller outside the library sees. Position and velocity are of the IMU point
    unless `to_cg` has moved them to the centre of gravity."""

    time: float
    position: np.ndarray  # (3,) NED
    velocity: np.ndarray  # (3,)
    attitude: np.ndarray  # (4,) q body -> NED, scalar first
    body_rate: np.ndarray  # (3,) w~ - b_g
    specific_force: np.ndarray  # (3,) f~ - b_a
    accel_bias: np.ndarray
    gyro_bias: np.ndarray
    baro_bias: float | None
    covariance: np.ndarray  # (15|16, 15|16) error state, order of ERROR_STATE_NAMES
    innovations: Mapping[str, InnovationStats]

    @property
    def height(self) -> float:
        return -float(self.position[2])

    @property
    def vertical_speed(self) -> float:
        """Rate of climb (up positive)."""
        return -float(self.velocity[2])

    def std(self, name: str) -> float:
        """1-sigma of one error-state component, e.g. `"position_d"` (see `ERROR_STATE_NAMES`)."""
        i = ERROR_STATE_NAMES.index(name)
        return float(np.sqrt(self.covariance[i, i]))

    def euler_deg(self) -> np.ndarray:
        """(roll, pitch, yaw) in degrees, aerospace ZYX order. For plots: near pitch +-90 deg
        the angles are not defined well, so never feed this back into a controller."""
        R = quat_to_dcm(self.attitude)
        roll = np.arctan2(R[2, 1], R[2, 2])
        pitch = -np.arcsin(np.clip(R[2, 0], -1.0, 1.0))
        yaw = np.arctan2(R[1, 0], R[0, 0])
        return np.degrees([roll, pitch, yaw])


def to_cg(estimate: NavEstimate, imu_offset: np.ndarray) -> NavEstimate:
    """Move position and velocity from the IMU point to the centre of gravity.

    `imu_offset` is the IMU position relative to the CG in the body frame (`r`):

        p_cg = p - R r,    v_cg = v - R (w x r)

    The covariance follows by the Jacobian of this map (the attitude and gyro-bias errors leak
    into the CG position and velocity through the lever arm). Attitude, rate and the specific
    force stay those measured at the IMU.
    """
    r = np.asarray(imu_offset, dtype=float)
    R = quat_to_dcm(estimate.attitude)
    w_cross_r = np.cross(estimate.body_rate, r)
    n = estimate.covariance.shape[0]
    J = np.eye(n)
    J[POS, ATT] = R @ skew(r)
    J[VEL, ATT] = R @ skew(w_cross_r)
    J[VEL, GYRO_BIAS] = -R @ skew(r)
    return replace(
        estimate,
        position=estimate.position - R @ r,
        velocity=estimate.velocity - R @ w_cross_r,
        covariance=J @ estimate.covariance @ J.T,
    )


def as_vertical_estimate(estimate: NavEstimate) -> VerticalEstimate:
    """The height and climb rate of an EKF estimate, for parts of the library that take a
    `VerticalEstimate`."""
    return VerticalEstimate(
        time=estimate.time,
        height=estimate.height,
        speed=estimate.vertical_speed,
        height_std=estimate.std("position_d"),
        speed_std=estimate.std("velocity_d"),
    )


# ----------------------------------------------------------------------------------------------
# The filter
# ----------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class EkfSnapshot:
    """The whole mutable state of the filter at one time (for replaying delayed fixes)."""

    time: float
    nominal: NominalState
    covariance: np.ndarray
    specific_force: np.ndarray
    body_rate: np.ndarray


class FlightPhase(Enum):
    PAD = "pad"  # at rest: zero-velocity updates at the IMU rate
    FLIGHT = "flight"  # liftoff seen in the readings


class ReplayBufferError(ValueError):
    """A delayed fix is older than the filter remembers (or the buffer is switched off)."""


@dataclass(frozen=True)
class _ImuStep:
    """One prediction in the replay buffer: the state before it and the readings it used."""

    before: EkfSnapshot
    specific_force: np.ndarray
    angular_rate: np.ndarray
    dt: float

    @property
    def end_time(self) -> float:
        return self.before.time + self.dt


@dataclass(frozen=True)
class _LoggedUpdate:
    """A measurement update already applied, kept so a replay can apply it again in order."""

    time: float
    apply: Callable[[ErrorStateEkf], object]


_TIME_EPS = 1e-9  # s, slack when comparing times that were built by adding steps
_MOTION_SENSORS = ("baro", "gps_position", "gps_velocity")  # a gated-out one on the pad: motion


class ErrorStateEkf:
    def __init__(
        self,
        attitude: np.ndarray,
        covariance: np.ndarray,
        noise: EkfNoise,
        *,
        position: np.ndarray | None = None,
        velocity: np.ndarray | None = None,
        accel_bias: np.ndarray | None = None,
        gyro_bias: np.ndarray | None = None,
        baro_bias: float | None = None,
        gravity: float | Callable[[float], float] = STANDARD_GRAVITY_M_S2,
        gate_probability: float | None = 1e-3,
        time: float = 0.0,
        replay_horizon: float = 0.0,
        zupt_std: float | None = None,
        liftoff_threshold_g: float | None = None,
        liftoff_samples: int = 3,
        pad_specific_force: float | None = None,
        pad_specific_force_std: float = 0.0,
        liftoff_fraction: float = 0.1,
        liftoff_sigmas: float = 6.0,
    ) -> None:
        """Start at `attitude` (unit quaternion, body -> NED) with the error covariance `covariance`
        (15x15, or 16x16 when `baro_bias` is given: the barometer bias is then estimated).

        `gravity` is a number or a function of height above the pad (m/s^2, along Down).
        `gate_probability` is the false-rejection probability of the chi-square gate; `None`
        turns the gate off.

        `replay_horizon` (s) is how far back a delayed GPS fix may be (`update_gps_delayed`);
        0 keeps no history. `zupt_std` (m/s) starts the filter on the pad: `process_imu` then
        applies a zero-velocity update with that spread on every sample until the readings show
        liftoff, on `liftoff_samples` samples in a row (a tuning value) over the threshold:

        - `liftoff_threshold_g` given: `|f| > liftoff_threshold_g g0` (an absolute override);
        - else `pad_specific_force` (mean `|f|` measured on the pad, `pad_specific_force_std` its
          sample spread) given: `|f| > f_pad + max(liftoff_fraction f_pad, liftoff_sigmas sigma)`,
          so any rocket whose thrust exceeds `(1 + liftoff_fraction)` of its weight triggers
          (a thrust-to-weight ratio of 1.85 reads 1.85 g, below a fixed 2 g);
        - else a fixed 2 g.

        A sample past half way to the threshold is not used for a zero-velocity update either (the
        rocket may be moving already: the accelerometer trend). Gated-out baro/GPS updates are
        motion seen by another sensor: two in a row end the pad phase too. `None` starts in
        flight.
        """
        zero = np.zeros(3)
        q = np.asarray(attitude, dtype=float)
        self._nominal = NominalState(
            np.array(zero if position is None else position, dtype=float),
            np.array(zero if velocity is None else velocity, dtype=float),
            q / np.linalg.norm(q),
            np.array(zero if accel_bias is None else accel_bias, dtype=float),
            np.array(zero if gyro_bias is None else gyro_bias, dtype=float),
            baro_bias,
        )
        P = np.array(covariance, dtype=float)
        n = self._nominal.error_dim
        if P.shape != (n, n):
            raise ValueError(f"covariance must be {n}x{n}, got {P.shape}")
        self._P = 0.5 * (P + P.T)
        self._noise = noise
        self._gravity = gravity if callable(gravity) else (lambda _height: float(gravity))
        self._gate_probability = gate_probability
        self._time = time
        self._specific_force = zero.copy()
        self._body_rate = zero.copy()
        self._innovations: dict[str, InnovationStats] = {}
        self.rejected_count: dict[str, int] = {}
        if replay_horizon < 0.0:
            raise ValueError("replay_horizon must not be negative")
        self._replay_horizon = float(replay_horizon)
        self._steps: list[_ImuStep] = []
        self._update_log: list[_LoggedUpdate] = []
        self._phase = FlightPhase.FLIGHT if zupt_std is None else FlightPhase.PAD
        self._zupt_std = zupt_std
        if liftoff_threshold_g is not None:
            self._pad_force = STANDARD_GRAVITY_M_S2
            self._liftoff_threshold = liftoff_threshold_g * STANDARD_GRAVITY_M_S2
        elif pad_specific_force is not None:
            self._pad_force = float(pad_specific_force)
            self._liftoff_threshold = self._pad_force + max(
                liftoff_fraction * self._pad_force, liftoff_sigmas * pad_specific_force_std
            )
        else:
            self._pad_force = STANDARD_GRAVITY_M_S2
            self._liftoff_threshold = 2.0 * STANDARD_GRAVITY_M_S2
        # ZUPT is held back beyond this: half way from the pad reading to the liftoff threshold
        self._zupt_ceiling = 0.5 * (self._pad_force + self._liftoff_threshold)
        self._liftoff_samples = liftoff_samples
        self._liftoff_count = 0
        self._motion_rejections = 0
        self.liftoff_time: float | None = None

    # --- prediction ------------------------------------------------------------------------

    def process_imu(self, specific_force: np.ndarray, angular_rate: np.ndarray, dt: float) -> None:
        """One IMU sample: predict, and on the pad hold the velocity at zero until liftoff.

        Liftoff is read from the accelerometer alone, never from the truth. A sample above the
        threshold is not used for a zero-velocity update (the rocket may already be moving);
        `liftoff_samples` of them in a row end the pad phase.
        """
        self.predict(specific_force, angular_rate, dt)
        if self._phase is not FlightPhase.PAD:
            return
        magnitude = float(np.linalg.norm(specific_force))
        if magnitude > self._liftoff_threshold:
            self._liftoff_count += 1
            if self._liftoff_count >= self._liftoff_samples:
                self._end_pad_phase()
            return
        self._liftoff_count = 0
        if magnitude > self._zupt_ceiling:
            return  # the trend says the rocket may be moving: no zero-velocity claim
        assert self._zupt_std is not None
        self.update_zero_velocity(self._zupt_std)

    def _end_pad_phase(self) -> None:
        self._phase = FlightPhase.FLIGHT
        self.liftoff_time = self._time

    def set_noise(self, noise: EkfNoise) -> None:
        """Change the process noise from now on (e.g. a louder accelerometer while the motor
        burns). A replay re-runs old steps with the noise in force at the time of the replay."""
        self._noise = noise

    @property
    def phase(self) -> FlightPhase:
        return self._phase

    def predict(self, specific_force: np.ndarray, angular_rate: np.ndarray, dt: float) -> None:
        """Advance by `dt` with the readings `f~`, `w~` held over the step."""
        f_raw = np.asarray(specific_force, dtype=float)
        w_raw = np.asarray(angular_rate, dtype=float)
        if self._replay_horizon > 0.0:
            self._steps.append(_ImuStep(self.snapshot(), f_raw.copy(), w_raw.copy(), dt))
        x = self._nominal
        gravity = self._gravity(-float(x.position[2]))
        F = transition_matrix(x, f_raw, w_raw, dt)
        Q = self._noise.covariance(dt, x.error_dim)
        self._P = F @ self._P @ F.T + Q
        self._P = 0.5 * (self._P + self._P.T)
        self._nominal = propagate_nominal(x, f_raw, w_raw, dt, gravity)
        self._specific_force = f_raw - x.accel_bias
        self._body_rate = w_raw - x.gyro_bias
        self._time += dt
        self._trim_history()

    # --- updates ---------------------------------------------------------------------------

    def update_baro(self, height: float, height_std: float, lag_time: float = 0.0) -> bool:
        """A height above the pad from the barometer (up positive). `lag_time` is the sensor's lag:
        the reading is of the height `lag_time` ago, which adds `(lag_time v_D)^2` to the noise."""
        self._log_update(lambda ekf: ekf.update_baro(height, height_std, lag_time))
        predicted, H = baro_model(self._nominal)
        variance = height_std**2 + (lag_time * self._nominal.velocity[2]) ** 2
        return self._apply("baro", np.array([height]) - predicted, H, np.array([[variance]]))

    def update_gps_position(
        self,
        position: np.ndarray,
        horizontal_std: float,
        vertical_std: float,
        lever: np.ndarray | None = None,
    ) -> bool:
        """A GPS position (NED, antenna). `lever` is IMU -> antenna in the body frame."""
        self._log_update(
            lambda ekf: ekf.update_gps_position(position, horizontal_std, vertical_std, lever)
        )
        predicted, H = gps_position_model(self._nominal, _vector_or_zero(lever))
        R = np.diag([horizontal_std**2, horizontal_std**2, vertical_std**2])
        return self._apply("gps_position", np.asarray(position, dtype=float) - predicted, H, R)

    def update_gps_velocity(
        self, velocity: np.ndarray, std: float, lever: np.ndarray | None = None
    ) -> bool:
        """A GPS velocity (NED, antenna)."""
        self._log_update(lambda ekf: ekf.update_gps_velocity(velocity, std, lever))
        predicted, H = gps_velocity_model(self._nominal, _vector_or_zero(lever), self._body_rate)
        R = np.eye(3) * std**2
        return self._apply("gps_velocity", np.asarray(velocity, dtype=float) - predicted, H, R)

    def update_gps(
        self,
        position: np.ndarray,
        velocity: np.ndarray,
        horizontal_std: float,
        vertical_std: float,
        velocity_std: float,
        lever: np.ndarray | None = None,
    ) -> tuple[bool, bool]:
        """A GPS fix: position, then velocity. Each is gated on its own; returns both verdicts."""
        return (
            self.update_gps_position(position, horizontal_std, vertical_std, lever),
            self.update_gps_velocity(velocity, velocity_std, lever),
        )

    def update_mag(self, field_body: np.ndarray, std: float, field_ned: np.ndarray) -> bool:
        """A calibrated magnetometer reading against the known field `field_ned`."""
        self._log_update(lambda ekf: ekf.update_mag(field_body, std, field_ned))
        predicted, H = magnetometer_model(self._nominal, np.asarray(field_ned, dtype=float))
        R = np.eye(3) * std**2
        return self._apply("mag", np.asarray(field_body, dtype=float) - predicted, H, R)

    def update_zero_velocity(self, std: float) -> bool:
        """On the pad: the velocity is zero, to within `std` (m/s)."""
        self._log_update(lambda ekf: ekf.update_zero_velocity(std))
        predicted, H = zero_velocity_model(self._nominal)
        return self._apply("zupt", -predicted, H, np.eye(3) * std**2)

    # --- delayed fixes: buffer and replay ---------------------------------------------------

    @property
    def oldest_replayable_time(self) -> float | None:
        """The earliest measurement time `update_gps_delayed` accepts (None: no history)."""
        return self._steps[0].before.time if self._steps else None

    def update_gps_delayed(
        self,
        measurement_time: float,
        position: np.ndarray,
        velocity: np.ndarray,
        horizontal_std: float,
        vertical_std: float,
        velocity_std: float,
        lever: np.ndarray | None = None,
    ) -> tuple[bool, bool]:
        """A GPS fix valid at `measurement_time`, which arrived late (Larsen et al. 1998).

        The filter goes back to the start of the IMU step that contains `measurement_time`,
        predicts to that instant, applies the fix there, and runs everything it had done since
        (predictions with the stored readings, and the other updates) again up to now. Applying
        the fix as if it were current would be wrong by `v * latency`.

        Raises `ReplayBufferError` when the fix is older than the buffer (`replay_horizon`).
        Returns the gate verdicts of position and velocity, like `update_gps`.
        """
        if measurement_time > self._time + _TIME_EPS:
            raise ValueError(
                f"a GPS fix cannot be valid in the future (t = {measurement_time:.4f} s, "
                f"filter time {self._time:.4f} s)"
            )
        if measurement_time >= self._time - _TIME_EPS:
            return self.update_gps(
                position, velocity, horizontal_std, vertical_std, velocity_std, lever
            )
        oldest = self.oldest_replayable_time
        if oldest is None or measurement_time < oldest - _TIME_EPS:
            raise ReplayBufferError(
                f"the GPS fix is valid at t = {measurement_time:.4f} s, but the replay buffer "
                + (
                    "is off (replay_horizon = 0)"
                    if oldest is None
                    else f"starts at t = {oldest:.4f} s (replay_horizon = "
                    f"{self._replay_horizon:g} s, filter time {self._time:.4f} s); "
                    "raise replay_horizon above the GPS latency"
                )
            )
        verdicts: list[tuple[bool, bool]] = []

        def apply_fix(ekf: ErrorStateEkf) -> None:
            verdicts.append(
                ekf.update_gps(
                    position, velocity, horizontal_std, vertical_std, velocity_std, lever
                )
            )

        rejected_before = dict(self.rejected_count)
        self._replay_with(_LoggedUpdate(measurement_time, apply_fix))
        # Re-run updates must not count their rejections twice; the fix's own are kept.
        self.rejected_count = rejected_before
        position_ok, velocity_ok = verdicts[-1]
        for name, ok in (("gps_position", position_ok), ("gps_velocity", velocity_ok)):
            if not ok:
                self.rejected_count[name] = self.rejected_count.get(name, 0) + 1
        return position_ok, velocity_ok

    def _replay_with(self, late: _LoggedUpdate) -> None:
        """Roll back to the step holding `late.time`, then redo history with `late` in place."""
        k = next(
            i
            for i in range(len(self._steps) - 1, -1, -1)
            if self._steps[i].before.time <= late.time + _TIME_EPS
        )
        start = self._steps[k].before.time
        tail = self._steps[k:]
        events = [u for u in self._update_log if u.time > start + _TIME_EPS]
        position = sum(1 for u in events if u.time <= late.time + _TIME_EPS)
        events.insert(position, late)
        self._steps = self._steps[:k]
        self._update_log = [u for u in self._update_log if u.time <= start + _TIME_EPS]
        self.restore(tail[0].before)

        for step in tail:
            end = step.end_time
            done = 0.0  # part of this step already predicted
            while events and events[0].time < end - _TIME_EPS:
                event = events.pop(0)
                part = event.time - (step.before.time + done)
                if part > _TIME_EPS:
                    self.predict(step.specific_force, step.angular_rate, part)
                    done += part
                event.apply(self)
            if step.dt - done > _TIME_EPS:
                self.predict(step.specific_force, step.angular_rate, step.dt - done)
            while events and events[0].time <= end + _TIME_EPS:
                events.pop(0).apply(self)

    def _log_update(self, apply: Callable[[ErrorStateEkf], object]) -> None:
        if self._replay_horizon > 0.0:
            self._update_log.append(_LoggedUpdate(self._time, apply))

    def _trim_history(self) -> None:
        """Forget steps that ended more than `replay_horizon` ago, and the updates before them."""
        if self._replay_horizon <= 0.0:
            return
        keep_from = self._time - self._replay_horizon
        while self._steps and self._steps[0].end_time < keep_from - _TIME_EPS:
            self._steps.pop(0)
        if self._steps:
            oldest = self._steps[0].before.time
            self._update_log = [u for u in self._update_log if u.time > oldest - _TIME_EPS]

    def _apply(self, name: str, innovation: np.ndarray, H: np.ndarray, R: np.ndarray) -> bool:
        result = gated_update(self._P, innovation, H, R, self._gate_probability)
        self._innovations[name] = InnovationStats(
            result.innovation, result.innovation_cov, result.nis, result.dof, result.accepted
        )
        if not result.accepted:
            self.rejected_count[name] = self.rejected_count.get(name, 0) + 1
            self._note_rejection(name)
            return False
        if name != "zupt":
            self._motion_rejections = 0
        self._nominal = self._nominal.inject(result.correction)
        # Reset: the attitude error is now zero, but the covariance was in the old error frame.
        G = np.eye(self._nominal.error_dim)
        G[ATT, ATT] = np.eye(3) - skew(0.5 * result.correction[ATT])
        self._P = G @ result.cov @ G.T
        self._P = 0.5 * (self._P + self._P.T)
        return True

    def _note_rejection(self, name: str) -> None:
        """On the pad a baro/GPS reading the zero-velocity filter cannot explain is motion."""
        if self._phase is not FlightPhase.PAD or name not in _MOTION_SENSORS:
            return
        self._motion_rejections += 1
        if self._motion_rejections >= 2:
            self._end_pad_phase()

    # --- output and state ------------------------------------------------------------------

    def estimate(self) -> NavEstimate:
        x = self._nominal
        return NavEstimate(
            time=self._time,
            position=x.position.copy(),
            velocity=x.velocity.copy(),
            attitude=x.attitude.copy(),
            body_rate=self._body_rate.copy(),
            specific_force=self._specific_force.copy(),
            accel_bias=x.accel_bias.copy(),
            gyro_bias=x.gyro_bias.copy(),
            baro_bias=x.baro_bias,
            covariance=self._P.copy(),
            innovations=dict(self._innovations),
        )

    @property
    def nominal(self) -> NominalState:
        return self._nominal

    @property
    def time(self) -> float:
        return self._time

    def snapshot(self) -> EkfSnapshot:
        return EkfSnapshot(
            self._time,
            self._nominal,
            self._P.copy(),
            self._specific_force.copy(),
            self._body_rate.copy(),
        )

    def restore(self, snapshot: EkfSnapshot) -> None:
        self._time = snapshot.time
        self._nominal = snapshot.nominal
        self._P = snapshot.covariance.copy()
        self._specific_force = snapshot.specific_force.copy()
        self._body_rate = snapshot.body_rate.copy()


def _vector_or_zero(v: np.ndarray | None) -> np.ndarray:
    return np.zeros(3) if v is None else np.asarray(v, dtype=float)
