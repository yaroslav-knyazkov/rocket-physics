"""`Trajectory`: the array-shaped result of integrating one state layout over an ensemble (§5.2,
§5.3). `t` and `y` carry the leading ensemble axis from day one (D3) so retrofitting it later never
has to touch every model, integrator, metric and test.

No caller indexes a raw column: every quantity is read through a named accessor built on
`layout.slices`, which is what lets a metric survive a later change of state layout.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np

from rocket_physics.errors import ConfigError
from rocket_physics.types.frames import REST_SPEED_EPS, LaunchFrame
from rocket_physics.types.state import State


@dataclass(frozen=True, eq=False)
class Trajectory:
    """`t: (K,)`, `y: (N, K, n_state)`, `layout`, `aux: dict[str, ndarray]`. `N` is the ensemble
    size (1 for a single run). Raises on construction rather than silently broadcasting a
    mismatched shape — that mismatch is exactly the bug class this type exists to prevent.

    `eq=False` + a hand-written `__eq__`: the dataclass-generated one compares fields as a tuple
    (`(self.t, self.y, ...) == (other.t, other.y, ...)`), and `self.y == other.y` for a
    multi-element `ndarray` returns an array, not a `bool` — `tuple.__eq__` then raises
    `ValueError` trying to coerce it. `__hash__` is correctly left as `None` (unhashable) by
    Python's normal class-creation rule for "defines `__eq__`, does not define `__hash__`" — this
    type holds arrays and a `dict`, neither of which is hashable anyway."""

    t: np.ndarray
    y: np.ndarray
    layout: State
    aux: dict[str, np.ndarray] = field(default_factory=dict)
    frame: LaunchFrame | None = None

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, Trajectory):
            return NotImplemented
        return (
            self.layout == other.layout
            and self.frame == other.frame
            and np.array_equal(self.t, other.t)
            and np.array_equal(self.y, other.y)
            and self.aux.keys() == other.aux.keys()
            and all(np.array_equal(self.aux[k], other.aux[k]) for k in self.aux)
        )

    def __post_init__(self) -> None:
        if self.t.ndim != 1:
            raise ConfigError(f"Trajectory.t must be 1-D (K,), got shape {self.t.shape}")
        if self.y.ndim != 3:
            raise ConfigError(f"Trajectory.y must be 3-D (N, K, n_state), got shape {self.y.shape}")
        (k,) = self.t.shape
        _n, y_k, y_n_state = self.y.shape
        if y_k != k:
            raise ConfigError(f"Trajectory.y has K={y_k} but Trajectory.t has K={k}")
        if y_n_state != self.layout.n_state:
            raise ConfigError(
                f"Trajectory.y has n_state={y_n_state} but layout {self.layout.kind!r} "
                f"expects n_state={self.layout.n_state}"
            )
        ensemble_shape = self.y.shape[:-1]  # (N, K) — every aux array must align with this
        for name, array in self.aux.items():
            if array.shape != ensemble_shape:
                raise ConfigError(
                    f"Trajectory.aux[{name!r}] has shape {array.shape} but must match the "
                    f"(N, K) ensemble/step shape {ensemble_shape}"
                )

    def _scalar_field(self, name: str) -> np.ndarray:
        slices = self.layout.slices
        if name not in slices:
            raise ConfigError(f"layout {self.layout.kind!r} has no field {name!r}")
        return self.y[..., slices[name]].squeeze(-1)

    @property
    def _is_cartesian(self) -> bool:
        return self.layout.kind == "point_cartesian"

    def _vector_field(self, name: str) -> np.ndarray:
        return self.y[..., self.layout.slices[name]]

    def _launch_frame(self) -> LaunchFrame:
        if self.frame is None:
            raise ConfigError(
                "this Trajectory has no LaunchFrame, so site quantities are undefined"
            )
        return self.frame

    @property
    def position_site(self) -> np.ndarray:
        """Position in the launch-site axes (North, East, Down), shape `(N, K, 3)`."""
        return self._launch_frame().position_site(self.t, self._vector_field("pos"))

    @property
    def velocity_site(self) -> np.ndarray:
        """Velocity relative to the ground in the launch-site axes, shape `(N, K, 3)`."""
        return self._launch_frame().velocity_site(
            self.t, self._vector_field("pos"), self._vector_field("vel")
        )

    @property
    def downrange(self) -> np.ndarray:
        """Horizontal distance from the pad, shape `(N, K)`."""
        return np.hypot(self.position_site[..., 0], self.position_site[..., 1])

    @property
    def heading(self) -> np.ndarray:
        """Compass bearing of the ground velocity (radians from North towards East), shape
        `(N, K)`; NaN while the horizontal speed is below `REST_SPEED_EPS`."""
        north, east = self.velocity_site[..., 0], self.velocity_site[..., 1]
        return np.where(np.hypot(north, east) < REST_SPEED_EPS, np.nan, np.arctan2(east, north))

    @property
    def altitude(self) -> np.ndarray:
        """Height above sea level, shape `(N, K)` (`h` in the older layouts)."""
        if self._is_cartesian:
            return self._launch_frame().altitude(self._vector_field("pos"))
        return self._scalar_field("h")

    @property
    def speed(self) -> np.ndarray:
        """Shape `(N, K)`. Cartesian layout: the norm of the ground velocity. Older layouts: `V`,
        the signed speed along the `theta` direction (negative on descent of an exactly vertical
        flight; use `abs` for the true speed)."""
        if self._is_cartesian:
            return np.linalg.norm(self.velocity_site, axis=-1)
        return self._scalar_field("V")

    @property
    def flight_path_angle(self) -> np.ndarray:
        """theta — the velocity vector's angle above the horizontal.

        This is a **kinematic** quantity, not a rotational state: M1 has no torque equation, so
        theta only changes because gravity has a component normal to the velocity (§5.4.1). When
        M2 introduces a genuine `pitch` state, the two must stay separately named — they differ
        exactly by the angle of attack, which is identically zero here.

        At `d=1` (vertical ascent) theta is not a stored state column at all: the dtheta/dt
        equation drops out and theta is identically pi/2 by construction, so this accessor
        synthesises the constant rather than indexing a column that does not exist.
        """
        if self._is_cartesian:
            velocity = self.velocity_site
            speed = np.linalg.norm(velocity, axis=-1)
            safe_speed = np.where(speed < REST_SPEED_EPS, 1.0, speed)
            angle = np.arcsin(np.clip(-velocity[..., 2] / safe_speed, -1.0, 1.0))
            return np.where(speed < REST_SPEED_EPS, np.nan, angle)
        if self.layout.kind != "point":
            raise ConfigError(
                f"flight_path_angle is only defined for the point layouts, got {self.layout.kind!r}"
            )
        if "theta" in self.layout.slices:
            return self._scalar_field("theta")
        return np.full(self.y.shape[:-1], np.pi / 2)

    def to_dict(self) -> dict[str, Any]:
        """A JSON-safe representation: every `ndarray` becomes a nested list."""
        return {
            "t": self.t.tolist(),
            "y": self.y.tolist(),
            "layout": {
                "kind": self.layout.kind,
                "d": self.layout.d,
                "fields": [list(f) for f in self.layout.fields],
                "n_state": self.layout.n_state,
            },
            "aux": {name: array.tolist() for name, array in self.aux.items()},
            "frame": None if self.frame is None else self.frame.to_dict(),
        }


# Produced by the integrator's event machinery, not re-derived downstream (§5.2).
EVENT_KINDS = frozenset(
    {"rail_exit", "burnout", "apogee", "max_q", "ground_impact", "airbrake_open"}
)


@dataclass(frozen=True)
class Event:
    """One detected event: `time` (refined, not the step time — §4.2 Seam 2), the ensemble
    `index` it occurred for, and its `kind` (one of `EVENT_KINDS`)."""

    time: float
    index: int
    kind: str

    def __post_init__(self) -> None:
        if self.kind not in EVENT_KINDS:
            raise ConfigError(f"Event.kind must be one of {sorted(EVENT_KINDS)}, got {self.kind!r}")

    def to_dict(self) -> dict[str, Any]:
        return {"time": self.time, "index": self.index, "kind": self.kind}


@dataclass(frozen=True)
class EventLog:
    """An ordered collection of `Event` records for one `Trajectory`."""

    events: tuple[Event, ...] = ()

    def to_dict(self) -> dict[str, Any]:
        return {"events": [event.to_dict() for event in self.events]}
