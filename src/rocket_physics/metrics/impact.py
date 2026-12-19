"""`metrics/impact.py` -- apogee above ground and impact, read from a finished run on flat ground
(terrain.tex, "Impact" and "Current case: flat ground").

The ground is flat at the launch-site height `h_0`, by default the altitude of the first sample
of each member, so `h_AGL = h - h_0`. Pass `ground_height` to use another level.

Impact is the first time after apogee that `h_AGL` goes from above zero to zero or below, found
between two neighbouring samples by linear interpolation. Samples before apogee never count, so
the pad at the start is not an impact. The run is not stopped at impact: samples after it are
not meaningful. A member that is still in the air at the end of the run, or never rose above the
ground, has **NaN** in every impact field (`Impact.landed` is False for it).

Docs: dev/docs/latex/systems/terrain.tex (no equation labels).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from rocket_physics.types.results import Landing
from rocket_physics.types.trajectory import Trajectory


@dataclass(frozen=True)
class Impact:
    """One value per ensemble member, shape `(N,)`; NaN where the member did not land.
    `north` and `east` are the position at impact in the launch-site axes, `ground_range` its
    distance from the launch point, `speed` the ground speed."""

    time: np.ndarray
    north: np.ndarray
    east: np.ndarray
    ground_range: np.ndarray
    speed: np.ndarray

    @property
    def landed(self) -> np.ndarray:
        return ~np.isnan(self.time)


def apogee_above_ground(trajectory: Trajectory, ground_height: float | None = None) -> np.ndarray:
    """Maximum height above the ground, per member, shape `(N,)`."""
    return np.nanmax(trajectory.altitude, axis=-1) - _ground(trajectory, ground_height)


def impact(trajectory: Trajectory, ground_height: float | None = None) -> Impact:
    """Impact time, position, ground range and speed, per member."""
    n_members = trajectory.altitude.shape[0]
    position = trajectory.position_site
    height_agl = trajectory.altitude - _ground(trajectory, ground_height)[:, None]

    out = {name: np.full(n_members, np.nan) for name in ("time", "north", "east", "speed")}
    for member in range(n_members):
        crossing = _crossing(height_agl[member])
        if crossing is None:
            continue
        k, fraction = crossing
        out["time"][member] = _lerp(trajectory.t, k, fraction)
        out["north"][member] = _lerp(position[member, :, 0], k, fraction)
        out["east"][member] = _lerp(position[member, :, 1], k, fraction)
        out["speed"][member] = _lerp(trajectory.speed[member], k, fraction)

    ground_range = np.hypot(out["north"] - position[:, 0, 0], out["east"] - position[:, 0, 1])
    return Impact(out["time"], out["north"], out["east"], ground_range, out["speed"])


def landings(found: Impact) -> tuple[Landing | None, ...]:
    """One `Landing` per member, `None` for a member that did not land."""
    return tuple(
        Landing(
            time=float(found.time[i]),
            north=float(found.north[i]),
            east=float(found.east[i]),
            ground_range=float(found.ground_range[i]),
            speed=float(found.speed[i]),
        )
        if found.landed[i]
        else None
        for i in range(found.time.shape[0])
    )


def _ground(trajectory: Trajectory, ground_height: float | None) -> np.ndarray:
    if ground_height is None:
        return trajectory.altitude[:, 0]
    return np.full(trajectory.altitude.shape[0], float(ground_height))


def _crossing(height_agl: np.ndarray) -> tuple[int, float] | None:
    """Index `k` of the first sample after apogee with `h_AGL[k] > 0 >= h_AGL[k+1]`, and how far
    between `k` and `k+1` the ground is; None if there is none."""
    if np.all(np.isnan(height_agl)):
        return None
    apogee_index = int(np.nanargmax(height_agl))
    if height_agl[apogee_index] <= 0.0:
        return None  # never above the ground
    after = height_agl[apogee_index:]
    # NaN compares False, so a NaN pair is never a crossing; a NaN anywhere before the crossing
    # means the descent was not seen, so the member counts as not landed.
    down = np.flatnonzero((after[:-1] > 0.0) & (after[1:] <= 0.0))
    if down.size == 0:
        return None
    k = apogee_index + int(down[0])
    if np.any(np.isnan(height_agl[: k + 1])):
        return None
    return k, height_agl[k] / (height_agl[k] - height_agl[k + 1])


def _lerp(values: np.ndarray, k: int, fraction: float) -> float:
    return float(values[k] + fraction * (values[k + 1] - values[k]))
