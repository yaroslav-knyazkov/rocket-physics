"""A GPS receiver: antenna lever arm, correlated plus white position error, loss above a limit.

    p_ant = p + R r_ant,   v_ant = v + R (omega x r_ant)
    e_p <- e^{-dt/tau} e_p + sigma_gm sqrt(1 - e^{-2 dt/tau}) n
    y_p = p_ant + e_p + diag(s_h, s_h, s_v) n,   y_v = v_ant + s_vel n
    valid = |f| <= a_max and |v| <= v_max and t >= (last time the limit was exceeded) + reacquire

The fix is of the state passed in (its time of validity); the task that owns the sensor delays it
by `spec.latency`. A fix that is not valid has NaN in it. Random numbers are drawn on every call,
valid or not, so a loss does not shift the later noise.
Implements: eq:sensors:gps
Docs: dev/docs/latex/models/sensors.tex.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from rocket_physics.config.avionics import GpsSpec
from rocket_physics.constants import STANDARD_GRAVITY_M_S2


@dataclass(frozen=True)
class GpsFix:
    time: float  # time of validity
    position: np.ndarray  # NED relative to the pad, (3,)
    velocity: np.ndarray  # NED, (3,)
    valid: bool


class Gps:
    def __init__(self, spec: GpsSpec, rng: np.random.Generator) -> None:
        self.spec = spec
        self._rng = rng
        self.period = 1.0 / spec.sample_rate_hz
        self._error = (
            spec.position_gm_std * rng.standard_normal(3)
            if spec.position_gm_tau > 0
            else np.zeros(3)
        )
        self._blocked_until = -np.inf
        self._sigma = np.array([spec.sigma_horizontal, spec.sigma_horizontal, spec.sigma_vertical])

    def measure(
        self,
        time: float,
        position: np.ndarray,
        velocity: np.ndarray,
        body_to_ned: np.ndarray,
        omega: np.ndarray,
        arm: np.ndarray,
        specific_force_norm: float,
        dt: float | None = None,
    ) -> GpsFix:
        """The fix for the CG state at `time`. `arm` is the body vector CG -> antenna,
        `specific_force_norm` the accelerometer magnitude (m/s^2) used for the loss limit."""
        spec = self.spec
        position = np.asarray(position, dtype=float)
        velocity = np.asarray(velocity, dtype=float)
        rot = np.asarray(body_to_ned, dtype=float)
        antenna_p = position + rot @ np.asarray(arm, dtype=float)
        antenna_v = velocity + rot @ np.cross(omega, arm)

        if specific_force_norm > spec.max_acceleration_g * STANDARD_GRAVITY_M_S2 or (
            np.linalg.norm(velocity) > spec.max_speed
        ):
            self._blocked_until = time + spec.reacquire
        valid = time >= self._blocked_until

        if not spec.noise_enabled:
            return GpsFix(time, antenna_p, antenna_v, True)
        dt = self.period if dt is None else dt
        if spec.position_gm_tau > 0.0:
            decay = np.exp(-dt / spec.position_gm_tau)
            kick = spec.position_gm_std * np.sqrt(1.0 - decay**2)
            self._error = decay * self._error + kick * self._rng.standard_normal(3)
        noisy_p = antenna_p + self._error + self._sigma * self._rng.standard_normal(3)
        noisy_v = antenna_v + spec.sigma_velocity * self._rng.standard_normal(3)
        if not valid:
            noisy_p, noisy_v = np.full(3, np.nan), np.full(3, np.nan)
        return GpsFix(time, noisy_p, noisy_v, valid)
