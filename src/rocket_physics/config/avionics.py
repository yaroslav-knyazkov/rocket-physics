"""Specs of the avionics sensors: IMU (accelerometer + gyro), barometer, GPS, magnetometer.

Every field is a plain number in SI units (a datasheet value is converted once, with the helpers
below), so `[dispersion.fields]` can vary any of them. A zero error term is switched off; setting
`noise_enabled = false` makes the whole sensor ideal (the reading is the truth).

Docs: dev/docs/latex/models/sensors.tex.
"""

from __future__ import annotations

import math

import pydantic

from rocket_physics.config._base import ConfigModel
from rocket_physics.constants import STANDARD_GRAVITY_M_S2

_NonNegative = pydantic.Field(default=0.0, ge=0.0, allow_inf_nan=False)
_Rate = pydantic.Field(gt=0.0, allow_inf_nan=False)


def micro_g_per_root_hz(value: float) -> float:
    """A noise density in `ug/sqrt(Hz)` as `m/s^2/sqrt(Hz)`."""
    return value * 1e-6 * STANDARD_GRAVITY_M_S2


def deg_per_s_per_root_hz(value: float) -> float:
    """A noise density in `deg/s/sqrt(Hz)` as `rad/s/sqrt(Hz)`."""
    return math.radians(value)


class _Spec(ConfigModel):
    refuses_unknown_keys = True


class BodyPoint(_Spec):
    """A point on the rocket axis, `station` metres aft of the nose tip, offset sideways by
    `offset_y`, `offset_z` (body axes)."""

    station: float = pydantic.Field(default=0.0, allow_inf_nan=False)
    offset_y: float = pydantic.Field(default=0.0, allow_inf_nan=False)
    offset_z: float = pydantic.Field(default=0.0, allow_inf_nan=False)

    def from_cg(self, station_cg: float) -> tuple[float, float, float]:
        """Body vector CG -> point: `(x_cg - x, y, z)`, the form the lever-arm terms use."""
        return (station_cg - self.station, self.offset_y, self.offset_z)


class InertialSensorSpec(_Spec):
    """An accelerometer or a gyro triad. Units: m/s^2 for the accelerometer, rad/s for the gyro."""

    sample_rate_hz: float = _Rate
    noise_enabled: bool = True
    noise_density: float = _NonNegative  # unit/sqrt(Hz); white noise sigma = N / sqrt(dt)
    noise_density_burn: float = _NonNegative  # added to N while the motor burns
    bias: float = pydantic.Field(default=0.0, allow_inf_nan=False)
    bias_std: float = _NonNegative  # turn-on bias spread, drawn once
    gm_std: float = _NonNegative  # Gauss-Markov bias instability (stationary sigma)
    gm_tau: float = _NonNegative  # s; 0 = no Gauss-Markov term
    rate_random_walk: float = _NonNegative  # unit/s/sqrt(s)
    scale_factor_std: float = _NonNegative  # drawn once, per axis
    misalignment_std: float = _NonNegative  # rad, drawn once, per off-diagonal term
    resolution: float = _NonNegative  # 0: no quantisation
    range: float | None = pydantic.Field(default=None, gt=0.0, allow_inf_nan=False)  # +-, per axis


class ImuSpec(_Spec):
    station: float = pydantic.Field(default=0.0, allow_inf_nan=False)
    offset_y: float = pydantic.Field(default=0.0, allow_inf_nan=False)
    offset_z: float = pydantic.Field(default=0.0, allow_inf_nan=False)
    accelerometer: InertialSensorSpec
    gyro: InertialSensorSpec

    @property
    def point(self) -> BodyPoint:
        return BodyPoint(station=self.station, offset_y=self.offset_y, offset_z=self.offset_z)


class PortErrorTable(_Spec):
    """Static-port pressure error `c_p(Mach)`: the port reads `p + c_p q`."""

    mach: list[float] = pydantic.Field(min_length=1)
    c_p: list[float] = pydantic.Field(min_length=1)

    @pydantic.model_validator(mode="after")
    def _check(self) -> PortErrorTable:
        if len(self.mach) != len(self.c_p):
            raise ValueError("port_error: mach and c_p must have the same length")
        if any(b <= a for a, b in zip(self.mach, self.mach[1:], strict=False)):
            raise ValueError("port_error: mach must be strictly increasing")
        return self


class BarometerSpec(_Spec):
    sample_rate_hz: float = _Rate
    noise_enabled: bool = True
    noise_std: float = _NonNegative  # Pa per reading
    bias: float = pydantic.Field(default=0.0, allow_inf_nan=False)
    bias_std: float = _NonNegative
    random_walk: float = _NonNegative  # Pa/sqrt(s)
    lag: float = _NonNegative  # s, first-order; 0 = none
    resolution: float = _NonNegative
    range_min: float | None = pydantic.Field(default=None, allow_inf_nan=False)
    range_max: float | None = pydantic.Field(default=None, allow_inf_nan=False)
    port_error: PortErrorTable | None = None


class GpsSpec(_Spec):
    sample_rate_hz: float = _Rate
    noise_enabled: bool = True
    latency: float = _NonNegative  # s between the fix's time of validity and its delivery
    sigma_horizontal: float = _NonNegative  # m
    sigma_vertical: float = _NonNegative  # m
    sigma_velocity: float = _NonNegative  # m/s
    position_gm_std: float = _NonNegative  # correlated position error, m
    position_gm_tau: float = _NonNegative  # s; 0 = none
    max_acceleration_g: float = pydantic.Field(default=4.0, gt=0.0, allow_inf_nan=False)
    max_speed: float = pydantic.Field(default=500.0, gt=0.0, allow_inf_nan=False)
    reacquire: float = _NonNegative  # s of no fix after the loss condition clears
    antenna: BodyPoint = BodyPoint()


class MagneticField(_Spec):
    """The site field. `declination_std_deg` is the uncertainty of the filter's reference."""

    total_uT: float = pydantic.Field(gt=0.0, allow_inf_nan=False)
    inclination_deg: float = pydantic.Field(ge=-90.0, le=90.0, allow_inf_nan=False)
    declination_deg: float = pydantic.Field(default=0.0, allow_inf_nan=False)
    declination_std_deg: float = _NonNegative


class MagnetometerSpec(_Spec):
    sample_rate_hz: float = _Rate
    noise_enabled: bool = True
    noise_std: float = _NonNegative  # uT per reading
    hard_iron_std: float = _NonNegative  # uT, residual after calibration, drawn once per axis
    soft_iron_std: float = _NonNegative  # residual matrix terms, drawn once
    burn_bias: float = _NonNegative  # uT, extra bias per axis while the motor burns
    resolution: float = _NonNegative
    range: float | None = pydantic.Field(default=None, gt=0.0, allow_inf_nan=False)
    field: MagneticField


_Multiplier = pydantic.Field(default=1.0, ge=0.0, allow_inf_nan=False)


class QScale(_Spec):
    """Multipliers of the process noise `Q`, per block of the error state (architecture §8.3):
    the tuning knob for errors the filter does not estimate (scale factor, misalignment)."""

    velocity: float = _Multiplier
    angle: float = _Multiplier
    accel_bias: float = _Multiplier
    gyro_bias: float = _Multiplier


class EkfSpec(_Spec):
    """`[avionics.ekf]`: what the estimator does, not what the sensors are. `zupt_std`,
    `pad_position_std` and `pad_velocity_std` are tuning values (the pad is at rest and surveyed,
    but never exactly)."""

    # Estimate a barometer bias (16 states). `None` (default): whenever a barometer is fitted, since
    # the pad pressure the heights are measured from has an error of its own (the mean of the pad
    # readings) that is one constant bias to the filter; `False` leaves it out (15 states).
    baro_bias_state: bool | None = None
    q_scale: QScale = QScale()
    replay_gps: bool = True  # buffer and replay a late GPS fix; False: use it as if current
    zupt_std: float = pydantic.Field(default=0.01, gt=0.0, allow_inf_nan=False)  # m/s
    pad_position_std: float = pydantic.Field(default=1.0, gt=0.0, allow_inf_nan=False)  # m
    pad_velocity_std: float = pydantic.Field(default=0.05, gt=0.0, allow_inf_nan=False)  # m/s
    # Liftoff is declared when the specific force passes the pad reading `f_pad` (the mean over
    # the pad readings) by max(liftoff_fraction f_pad, liftoff_sigmas sigma_pad); both tuning.
    liftoff_fraction: float = pydantic.Field(default=0.1, gt=0.0, allow_inf_nan=False)
    liftoff_sigmas: float = pydantic.Field(default=6.0, gt=0.0, allow_inf_nan=False)


class AvionicsSpec(_Spec):
    """The sensors fitted (`None`: not fitted) and the estimator that reads them.

    An IMU is required to run the filter; the pad alignment needs a magnetometer or
    `pad_roll_deg` (the compass azimuth of the body y axis on the rail). `liftoff_*` are tuning
    values. `consumer_*` is the clock of the user's controller task (`Avionics`): its rate
    defaults to the IMU rate, `consumer_latency` is the time it takes to compute.
    """

    imu: ImuSpec | None = None
    barometer: BarometerSpec | None = None
    gps: GpsSpec | None = None
    magnetometer: MagnetometerSpec | None = None
    pad_readings: int = pydantic.Field(default=200, ge=2)
    pad_roll_deg: float | None = pydantic.Field(default=None, allow_inf_nan=False)
    # Absolute override of the liftoff threshold (g); None: relative to the pad reading, see
    # `EkfSpec.liftoff_fraction`.
    liftoff_threshold_g: float | None = pydantic.Field(default=None, gt=0.0, allow_inf_nan=False)
    liftoff_samples: int = pydantic.Field(default=3, ge=1)
    gate_probability: float | None = pydantic.Field(default=1e-3, gt=0.0, lt=1.0)
    ekf: EkfSpec = EkfSpec()
    consumer_rate_hz: float | None = pydantic.Field(default=None, gt=0.0, allow_inf_nan=False)
    consumer_latency: float = _NonNegative
    consumer_start: float = _NonNegative  # s after ignition

    @property
    def baro_bias_estimated(self) -> bool:
        """Whether the filter carries a barometer-bias state (see `EkfSpec.baro_bias_state`)."""
        flag = self.ekf.baro_bias_state
        return self.barometer is not None if flag is None else flag
