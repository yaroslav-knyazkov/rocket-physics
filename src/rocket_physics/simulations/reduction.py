"""`simulations/reduction.py` -- L3: reduce a full state (6DOF, planar or point mass) to a planar
start, so a planar model can predict the apogee from the middle of a flight (architecture-dof-ekf
§6, decision D2; `dev/docs/latex-pending/de-r1.tex`).

`reduce(state, wind_hint, method)` is pure and cheap: no model, no integration. It returns a
`PlanarStart`: the planar state (`y0`, 14 columns), the plane, the wind seen by the planar model
and a `ReductionReport` of what the reduction dropped. Flying it is `run_flight` with
`Planar(rigid, start.plane_normal)` (`start.dynamics(rigid)`), `y0=start.y0`, a `t_grid` from
`start.t0`, `rail_length=None`, `air_velocity=start.air_velocity(frame)` and `stop_at="apogee"`.

Methods (all kept for comparison):

- `"air-relative"` (R3, the default): the vertical plane of the air-relative velocity
  `v - w(h_r)`. Exact for a point mass in a uniform wind; with no wind it is the ground-velocity
  method.
- `"ground-velocity"` (R2): the vertical plane of the ground velocity.
- `"launch-plane"` (R1): the fixed plane of the rail azimuth.

Axes are North, East, Down. `wind_hint` is `None` (no wind), one vector `(3,)` (a uniform wind), or
a profile `w(h)`: height above the pad (m, `-Down`, as the wind models) to the wind vector `(3,)`.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import Literal

import numpy as np

from rocket_physics.dynamics.attitude import quat_from_matrix, rotation_matrix
from rocket_physics.dynamics.loads import RigidBodyModels
from rocket_physics.dynamics.models import Planar
from rocket_physics.dynamics.surroundings import AirVelocity
from rocket_physics.errors import ConfigError
from rocket_physics.types.frames import LaunchFrame

Method = Literal["air-relative", "ground-velocity", "launch-plane"]
METHODS: tuple[str, ...] = ("air-relative", "ground-velocity", "launch-plane")

#: A wind hint: nothing, one vector, or a profile of the altitude.
WindHint = None | np.ndarray | tuple[float, float, float] | Callable[[float], np.ndarray]
WindProfile = Callable[[float], np.ndarray]

#: Below this horizontal speed (m/s) the direction of a velocity is no plane (§6.3).
MIN_HORIZONTAL_SPEED = 0.1

#: The apogee estimate for the shear bound uses this `g` (m/s^2); samples of the profile.
_G = 9.80665
_PROFILE_SAMPLES = 33

_DOWN = np.array([0.0, 0.0, 1.0])


@dataclass(frozen=True)
class ReductionReport:
    """What the reduction left out. Lengths in m, speeds in m/s, angles in rad, rates in rad/s.

    - `crosswind_dropped`: the wind hint across the plane, `w(h_r) . n`.
    - `ground_velocity_dropped`: the ground velocity across the plane, `v . n`.
    - `air_velocity_dropped`: the air-relative velocity across the plane, `(v - w) . n`: what the
      planar model does not see of the airflow (zero for the air-relative method).
    - `sideslip_dropped`: the angle of the rocket axis out of the plane, `asin(x_b . n)`.
    - `attitude_dropped`: the angle between the axis and its projection.
    - `yaw_rate_dropped`: the body rate along the in-plane normal of the axis.
    - `roll_rate`: the roll rate `p` (body x) of the full state.
    - `airspeed` / `airspeed_planar`: `|v - w|` before and in the planar start.
    - `shear_bound`: `eps_D = (max |w_perp(h) - w_perp(h_r)| / V_min)^2` over the heights up to
      the point-mass apogee (`None` unless the hint is a profile); `V_min` is the in-plane
      air-relative speed at `t_r`, at least 1 m/s.
    - `fallback`: why the plane did not come from the method's own velocity (`None` if it did).
    """

    method: str
    plane_azimuth: float
    crosswind_dropped: float
    ground_velocity_dropped: float
    air_velocity_dropped: float
    sideslip_dropped: float
    attitude_dropped: float
    yaw_rate_dropped: float
    roll_rate: float
    airspeed: float
    airspeed_planar: float
    shear_bound: float | None
    fallback: str | None


@dataclass(frozen=True)
class PlanarStart:
    """A planar run's start: `y0` `(1, 14)` at time `t0` in the vertical plane of unit normal
    `plane_normal` (`plane_direction` is its horizontal axis `e_p`, `plane_normal = e_D x e_p`),
    and the wind the planar model sees: `wind` (`None`, or altitude to a vector in the plane)."""

    y0: np.ndarray
    plane_normal: np.ndarray
    plane_direction: np.ndarray
    t0: float
    wind: WindProfile | None
    report: ReductionReport

    @property
    def point_state(self) -> np.ndarray:
        """The point-mass columns `(1, 7)`, to start a planar or 3D point-mass predictor."""
        return self.y0[:, 0:7].copy()

    def dynamics(self, rigid: RigidBodyModels) -> Planar:
        return Planar(rigid, self.plane_normal)

    def air_velocity(self, frame: LaunchFrame) -> AirVelocity | None:
        """The wind of the planar run for `run_flight(air_velocity=...)`, `None` for no wind."""
        del frame  # heights above the pad, as `reduce` reads them
        wind = self.wind
        if wind is None:
            return None

        def air_velocity(t: float | np.ndarray, pos: np.ndarray) -> np.ndarray:
            heights = -np.atleast_1d(np.reshape(pos, (-1, 3))[:, 2])
            out = np.stack([np.asarray(wind(float(h)), dtype=float) for h in heights])
            return out.reshape(np.shape(pos))

        return air_velocity


def reduce(
    state: np.ndarray,
    wind_hint: WindHint = None,
    method: Method = "air-relative",
    *,
    t: float = 0.0,
    frame: LaunchFrame | None = None,
    rail_azimuth_deg: float = 0.0,
) -> PlanarStart:
    """Reduce `state` at time `t` to a planar start (see the module doc).

    `state` is `(14,)` or `(1, 14)` (6DOF or planar; more columns, the actuator states, are
    ignored) or `(7,)` (a point mass, whose axis is the unit air-relative velocity and body rate
    zero). A wind profile is read at the height above the pad, `-Down` (the convention of the
    library's wind models), not at the altitude above sea level; `frame` is accepted for the
    callers' sake and does not change that. `rail_azimuth_deg`
    is the plane of `"launch-plane"` and the last fallback of the other two.

    Implements: eq:projection:air-plane, eq:projection:attitude
    """
    if method not in METHODS:
        raise ConfigError(f"reduce: method must be one of {METHODS}, got {method!r}")
    row = np.asarray(state, dtype=float).reshape(-1)
    if row.size != 7 and row.size < 14:
        raise ConfigError(f"reduce: state has {row.size} columns; expected 7 (point) or 14+")
    pos, vel, mass = row[0:3], row[3:6], float(row[6])
    profile = _profile(wind_hint)
    del frame  # the height is above the pad, whatever the site elevation (see the docstring)
    height = -float(pos[2])
    wind_here = np.zeros(3) if profile is None else _vector(profile(height))
    v_rel = vel - wind_here

    if row.size >= 14:
        rotation = rotation_matrix(row[7:11])
        omega_ned = rotation @ row[11:14]
        roll_rate = float(row[11])
    else:
        speed = float(np.linalg.norm(v_rel))
        axis = v_rel / speed if speed > 1e-9 else -_DOWN
        rotation = np.stack([axis, np.zeros(3), np.zeros(3)], axis=-1)  # only x_b is used
        omega_ned, roll_rate = np.zeros(3), 0.0
    x_b = rotation[:, 0]

    e_p, fallback = _plane_direction(method, vel, v_rel, x_b, rail_azimuth_deg)
    n = np.array([-e_p[1], e_p[0], 0.0])

    v_planar = float(vel @ e_p) * e_p + float(vel[2]) * _DOWN
    in_axis = x_b - float(x_b @ n) * n
    x_p = _plane_axis(in_axis, v_rel, e_p, n)
    y_b = n
    z_p = np.cross(x_p, y_b)
    quat = quat_from_matrix(np.stack([x_p, y_b, z_p], axis=-1))

    y0 = np.zeros((1, 14))
    y0[0, 0:3], y0[0, 3:6], y0[0, 6] = pos, v_planar, mass
    y0[0, 7:11] = quat
    y0[0, 12] = float(omega_ned @ n)  # body y of the planar frame is the normal

    wind = None if profile is None else _in_plane(profile, e_p)
    wind_planar = np.zeros(3) if wind is None else wind(height)
    report = ReductionReport(
        method=method,
        plane_azimuth=math.atan2(float(e_p[1]), float(e_p[0])),
        crosswind_dropped=float(wind_here @ n),
        ground_velocity_dropped=float(vel @ n),
        air_velocity_dropped=float(v_rel @ n),
        sideslip_dropped=math.asin(float(np.clip(x_b @ n, -1.0, 1.0))),
        attitude_dropped=math.acos(float(np.clip(x_b @ x_p, -1.0, 1.0))),
        yaw_rate_dropped=float(omega_ned @ z_p),
        roll_rate=roll_rate,
        airspeed=float(np.linalg.norm(v_rel)),
        airspeed_planar=float(np.linalg.norm(v_planar - wind_planar)),
        shear_bound=_shear_bound(wind_hint, height, vel, v_rel, e_p, n),
        fallback=fallback,
    )
    return PlanarStart(y0, n, e_p, float(t), wind, report)


def wind_from_attitude(velocity: np.ndarray, axis: np.ndarray) -> np.ndarray:
    """The horizontal wind implied by the attitude: `w = v - (v_D / x_D) x_b`, the wind for
    which the rocket points into the air-relative velocity (`alpha = 0`) and flies at the speed
    the vertical rate and the axis give. Valid once the pitch oscillation has damped and the
    flight is not horizontal (`|x_D|` of the unit axis at least 0.2, else `ConfigError`)."""
    v = np.asarray(velocity, dtype=float).reshape(3)
    x_b = np.asarray(axis, dtype=float).reshape(3)
    x_b = x_b / np.linalg.norm(x_b)
    if abs(x_b[2]) < 0.2:
        raise ConfigError(
            "wind_from_attitude: the axis is within 12 degrees of horizontal; the wind is not "
            "observable from the attitude there"
        )
    return v - (v[2] / x_b[2]) * x_b


# -- helpers ------------------------------------------------------------------------------------


def _vector(value: np.ndarray) -> np.ndarray:
    out = np.asarray(value, dtype=float).reshape(-1)
    if out.shape != (3,):
        raise ConfigError(f"reduce: a wind vector has 3 components, got {out.shape}")
    return out


def _profile(hint: WindHint) -> WindProfile | None:
    """The hint as a function of the height above the pad (`None` for no wind)."""
    if hint is None:
        return None
    if callable(hint):
        return hint
    vector = _vector(np.asarray(hint, dtype=float))
    return lambda h: vector


def _in_plane(profile: WindProfile, e_p: np.ndarray) -> WindProfile:
    """`w_p(h) = (w(h) . e_p) e_p + w_D e_D`: what a planar model can carry of the wind."""

    def planar(h: float) -> np.ndarray:
        w = _vector(profile(h))
        return float(w @ e_p) * e_p + float(w[2]) * _DOWN

    return planar


def _horizontal_direction(v: np.ndarray, minimum: float) -> np.ndarray | None:
    horizontal = np.array([v[0], v[1], 0.0])
    length = float(np.linalg.norm(horizontal))
    return None if length < minimum else horizontal / length


def _plane_direction(
    method: str, vel: np.ndarray, v_rel: np.ndarray, x_b: np.ndarray, rail_azimuth_deg: float
) -> tuple[np.ndarray, str | None]:
    """`e_p`, the horizontal direction of the plane, and why the method's own one was not used."""
    psi = math.radians(rail_azimuth_deg)
    rail = np.array([math.cos(psi), math.sin(psi), 0.0])
    if method == "launch-plane":
        return rail, None
    own = _horizontal_direction(vel if method == "ground-velocity" else v_rel, MIN_HORIZONTAL_SPEED)
    if own is not None:
        return own, None
    axis = _horizontal_direction(x_b, 1e-3)
    if axis is not None:
        return axis, "horizontal velocity below 0.1 m/s: the plane of the rocket axis"
    return rail, "no horizontal direction: the plane of the rail"


def _plane_axis(
    in_axis: np.ndarray, v_rel: np.ndarray, e_p: np.ndarray, n: np.ndarray
) -> np.ndarray:
    """The unit projection of the axis on the plane; an axis along the normal has none, so the
    in-plane air-relative velocity (or `e_p`) stands in."""
    length = float(np.linalg.norm(in_axis))
    if length > 1e-9:
        return in_axis / length
    flow = v_rel - float(v_rel @ n) * n
    flow_length = float(np.linalg.norm(flow))
    return flow / flow_length if flow_length > 1e-9 else e_p


def _shear_bound(
    hint: WindHint,
    height: float,
    vel: np.ndarray,
    v_rel: np.ndarray,
    e_p: np.ndarray,
    n: np.ndarray,
) -> float | None:
    """`eps_D` of the report (a profile only: a constant wind has no shear)."""
    if not callable(hint):
        return None
    climb = max(-float(vel[2]), 0.0)
    heights = np.linspace(height, height + climb**2 / (2.0 * _G), _PROFILE_SAMPLES)
    across = np.array([float(_vector(hint(float(h))) @ n) for h in heights])
    v_min = max(abs(float(v_rel @ e_p)), 1.0)
    return (float(np.max(np.abs(across - across[0]))) / v_min) ** 2
