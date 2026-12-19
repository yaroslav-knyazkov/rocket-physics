"""`simulations/march.py` -- L3: the step loop of a flight of the point mass.

Every member starts on the rail if it starts on the pad, and leaves it once its travel reaches
`rail_length`. A flying member meets four kinds of event: apogee (the Down velocity turns from up
to down), a canopy opening (at a height on the way down, or `delay` after apogee) and touch-down
(the height above the pad reaches zero on the way down). The step in which an event happens is cut
at the event time, found by bisection, so the output grid does not change. After touch-down a
member stays at rest on the ground, and the run ends once every member has landed.

An open canopy makes the equations stiff: an explicit step is only stable while
`rho C_D S V / m * dt` is small, so a step with an open canopy is cut into equal pieces until it
is (`_pieces`), and refused if that takes more than `MAX_PIECES`.

Random forces are drawn by the caller once per step: every RHS call receives the step index and
the four RK4 stages of a step (and the pieces of a cut step) share it.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from rocket_physics.config.recovery import Parachute
from rocket_physics.dynamics.axis import norm
from rocket_physics.dynamics.parachute import stiffness_rate
from rocket_physics.dynamics.rail import (
    from_rail_state,
    make_rail_rhs,
    starts_on_rail,
    to_rail_state,
)
from rocket_physics.dynamics.translational import (
    ForceSources,
    ModelOutput,
    StepRHS,
    air_density_at,
    make_point_rhs,
)
from rocket_physics.errors import ModelError
from rocket_physics.numerics.rk4 import FixedStepRK4
from rocket_physics.simulations.deployment import Deployment
from rocket_physics.types.trajectory import Event

#: Bisection tolerance (s) of an event time; the residual position error is this times the speed
#: (~1e-11 m).
EVENT_TIME_TOL_S = 1e-12

#: A step with an open canopy is cut until `rho C_D S V / m * dt` is below this. RK4 is stable up
#: to about 2.8; this keeps the error of the fast decay after an instant opening near 1e-5.
CANOPY_RATE_DT_LIMIT = 0.25

#: The most pieces a step may be cut into; beyond it the canopy is too heavy for the body.
MAX_PIECES = 10_000


@dataclass(frozen=True)
class FlightModels:
    """Builds the RHS of either phase for the rail directions of some members."""

    sources: ForceSources
    mass_flow_rate: Callable[[float], ModelOutput]

    def free(self, rail_direction: np.ndarray, chute_cd_area: np.ndarray | None = None) -> StepRHS:
        return make_point_rhs(self.sources, self.mass_flow_rate, rail_direction, chute_cd_area)

    def rail(self, rail_direction: np.ndarray) -> StepRHS:
        return make_rail_rhs(self.sources, self.mass_flow_rate, rail_direction)


@dataclass(frozen=True)
class MarchResult:
    """States `(N, K, 7)` at the `K` samples the run reached, whether each member is on the rail
    at each sample `(N, K)`, each member's rail exit speed `(N,)` (NaN for a member that never was
    on the rail, its last speed if it never left), the events, and the velocity at touch-down
    `(N, 3)` (NaN for a member that did not land)."""

    t: np.ndarray
    y: np.ndarray
    on_rail: np.ndarray
    exit_speed: np.ndarray
    events: tuple[Event, ...]
    touchdown_velocity: np.ndarray

    @property
    def landed(self) -> np.ndarray:
        return ~np.isnan(self.touchdown_velocity[:, 0])


@dataclass(frozen=True)
class _Crossing:
    """A state event: it happens in a step when `before` holds at the start and `after` at the end,
    for a member that is `eligible`. `apply(member, state, time)` records it."""

    eligible: np.ndarray
    before: Callable[[np.ndarray], np.ndarray]
    after: Callable[[np.ndarray], np.ndarray]
    apply: Callable[[int, np.ndarray, float], None]


def march(
    y0: np.ndarray,
    t_grid: np.ndarray,
    models: FlightModels,
    rail_direction: np.ndarray,
    rail_length: float | None,
    parachutes: tuple[Parachute, ...] = (),
) -> MarchResult:
    return _March(y0, t_grid, models, rail_direction, rail_length, parachutes).run()


class _March:
    def __init__(
        self,
        y0: np.ndarray,
        t_grid: np.ndarray,
        models: FlightModels,
        rail_direction: np.ndarray,
        rail_length: float | None,
        parachutes: tuple[Parachute, ...],
    ) -> None:
        n_members = y0.shape[0]
        self.t_grid, self.models = t_grid, models
        self.rail_direction, self.rail_length = rail_direction, rail_length
        self.surroundings = models.sources.surroundings
        self.pad_altitude = float(self.surroundings.altitude(np.zeros((1, 3)))[0])
        self.deployment = Deployment(parachutes, n_members)

        self.on_rail = (
            starts_on_rail(y0, rail_direction)
            if rail_length is not None
            else np.zeros(n_members, dtype=bool)
        )
        self.landed = np.zeros(n_members, dtype=bool)
        self.apogee_seen = np.zeros(n_members, dtype=bool)
        self.rest = np.zeros_like(y0)  # the state of a landed member
        self.touchdown_velocity = np.full((n_members, 3), np.nan)
        self.exit_speed = np.full(n_members, np.nan)
        self.events: list[Event] = []

        self.y = np.empty((n_members, t_grid.shape[0], y0.shape[1]))
        self.y[:, 0, :] = y0
        self.on_rail_log = np.empty((n_members, t_grid.shape[0]), dtype=bool)
        self.on_rail_log[:, 0] = self.on_rail

    # -- the loop --------------------------------------------------------------------------------

    def run(self) -> MarchResult:
        last = self.t_grid.shape[0] - 1
        for step in range(last):
            t_lo, t_hi = float(self.t_grid[step]), float(self.t_grid[step + 1])
            self.y[:, step + 1, :] = self._step(step, t_lo, t_hi)
            self.on_rail_log[:, step + 1] = self.on_rail
            if self.landed.all():
                last = step + 1
                break
        self.exit_speed[self.on_rail] = np.linalg.norm(self.y[self.on_rail, last, 3:6], axis=-1)
        return MarchResult(
            t=self.t_grid[: last + 1],
            y=self.y[:, : last + 1],
            on_rail=self.on_rail_log[:, : last + 1],
            exit_speed=self.exit_speed,
            events=tuple(sorted(self.events, key=lambda e: (e.time, e.index))),
            touchdown_velocity=self.touchdown_velocity,
        )

    def _step(self, step: int, t_lo: float, t_hi: float) -> np.ndarray:
        current = self.y[:, step, :]
        flying = ~self.on_rail & ~self.landed
        if self.on_rail.all():
            nxt = current.copy()
        else:
            nxt = self._free_step(
                current,
                self.rail_direction,
                self.deployment.cd_area(),
                ~self.landed,
                t_lo,
                t_hi,
                step,
            )
        if self.on_rail.any():
            self._rail_step(current, nxt, t_lo, t_hi, step)
        for member in np.flatnonzero(flying & self._has_event(current, nxt, t_lo, t_hi)):
            nxt[member] = self._fly_member(int(member), current[member], t_lo, t_hi, step)
        nxt[self.landed] = self.rest[self.landed]
        return nxt

    # -- the rail --------------------------------------------------------------------------------

    def _rail_step(
        self, current: np.ndarray, nxt: np.ndarray, t_lo: float, t_hi: float, step: int
    ) -> None:
        """Overwrite the members on the rail in `nxt` with their rail step; release those whose
        travel passed `rail_length`."""
        assert self.rail_length is not None
        rail_rhs = self.models.rail(self.rail_direction)
        r = _rk4(rail_rhs, to_rail_state(current, self.rail_direction), t_lo, t_hi, step)
        r[self.on_rail & (r[:, 0] < 0.0), 0:2] = 0.0  # slid back after a thrust shortfall
        nxt[self.on_rail] = from_rail_state(r, self.rail_direction)[self.on_rail]
        for member in np.flatnonzero(self.on_rail & (r[:, 0] >= self.rail_length)):
            nxt[member] = self._release(int(member), current[member], t_lo, t_hi, step)
            self.on_rail[member] = False

    def _release(
        self, member: int, y_lo: np.ndarray, t_lo: float, t_hi: float, step: int
    ) -> np.ndarray:
        """One member whose travel passes `rail_length` within the step: bisect the release time
        on the rail RHS, then fly the rest of the step free. Returns the state at `t_hi`."""
        assert self.rail_length is not None
        one = slice(member, member + 1)
        rail_rhs = self.models.rail(self.rail_direction[one])
        r_lo = to_rail_state(y_lo[np.newaxis], self.rail_direction[one])

        def rail_state_after(tau: float) -> np.ndarray:
            return _rk4(rail_rhs, r_lo, t_lo, t_lo + tau, step)

        tau = _first_true(lambda s: rail_state_after(s)[0, 0] >= self.rail_length, t_hi - t_lo)
        r_release = rail_state_after(tau)
        y_release = from_rail_state(r_release, self.rail_direction[one])
        if t_hi - (t_lo + tau) > 0.0:
            y_release = _rk4(
                self.models.free(self.rail_direction[one]), y_release, t_lo + tau, t_hi, step
            )
        self.exit_speed[member] = r_release[0, 1]
        self.events.append(Event(time=t_lo + tau, index=member, kind="rail_exit"))
        return y_release[0]

    # -- events of a flying member -----------------------------------------------------------------

    def _height(self, y: np.ndarray) -> np.ndarray:
        """Height above the pad (flat ground at the pad's height), per row of `y`."""
        return self.surroundings.altitude(y[:, 0:3]) - self.pad_altitude

    def _crossings(self) -> list[_Crossing]:
        """In the order they win a tie: apogee, canopies at a height, touch-down."""
        crossings = [
            _Crossing(
                eligible=~self.apogee_seen,
                before=lambda y: y[:, 5] < 0.0,
                after=lambda y: y[:, 5] >= 0.0,
                apply=self._apogee,
            )
        ]
        for p, parachute in enumerate(self.deployment.parachutes):
            if parachute.open_at == "height":
                assert parachute.height is not None
                crossings.append(self._canopy_crossing(p, parachute.height))
        crossings.append(
            _Crossing(
                eligible=~self.landed,
                before=lambda y: self._height(y) > 0.0,
                after=lambda y: self._height(y) <= 0.0,
                apply=self._land,
            )
        )
        return crossings

    def _canopy_crossing(self, p: int, height: float) -> _Crossing:
        return _Crossing(
            eligible=self.deployment.waiting_for_height(p),
            before=lambda y: self._height(y) > height,
            after=lambda y: self._height(y) <= height,
            apply=self._canopy_opener(p),
        )

    def _apogee(self, member: int, y: np.ndarray, t: float) -> None:
        self.apogee_seen[member] = True
        self.events.append(Event(time=t, index=member, kind="apogee"))
        self.deployment.apogee_reached(member, t)

    def _open_canopy(self, p: int, member: int, t: float) -> None:
        self.deployment.open(p, member)
        self.events.append(Event(time=t, index=member, kind="parachute_open"))

    def _land(self, member: int, y: np.ndarray, t: float) -> None:
        """Touch-down: the member rests where it hit, on the ground plane (Down = 0 at the pad)."""
        self.landed[member] = True
        self.touchdown_velocity[member] = y[3:6]
        self.rest[member] = [y[0], y[1], 0.0, 0.0, 0.0, 0.0, y[6]]
        self.events.append(Event(time=t, index=member, kind="ground_impact"))

    def _has_event(
        self, y_lo: np.ndarray, y_hi: np.ndarray, t_lo: float, t_hi: float
    ) -> np.ndarray:
        """Per member, whether some event happens within the step (before it is looked for)."""
        everyone = slice(None)
        found = np.zeros(y_lo.shape[0], dtype=bool)
        for crossing in self._crossings():
            found |= _crossed(crossing, y_lo, y_hi, everyone)
        for p, parachute in enumerate(self.deployment.parachutes):
            if parachute.open_at == "apogee":
                found |= self.deployment.due(p, t_lo, t_hi)
        return found

    def _fly_member(
        self, member: int, y: np.ndarray, t_lo: float, t_hi: float, step: int
    ) -> np.ndarray:
        """One member through a step with events: fly to the first event, apply it, and go on
        from there, until the end of the step or touch-down."""
        while True:
            y_hi = self._advance(member, y, t_lo, t_hi, step)
            found = self._first_event(member, y, y_hi, t_lo, t_hi, step)
            if found is None:
                return y_hi
            tau, apply = found
            y = self._advance(member, y, t_lo, t_lo + tau, step)
            t_lo += tau
            apply(member, y, t_lo)
            if self.landed[member]:
                return self.rest[member]
            if t_lo >= t_hi:
                return y

    def _first_event(
        self, member: int, y_lo: np.ndarray, y_hi: np.ndarray, t_lo: float, t_hi: float, step: int
    ) -> tuple[float, Callable[[int, np.ndarray, float], None]] | None:
        """The earliest event of the member in the step, as its time after `t_lo` and what to
        apply; None if there is none."""
        one = slice(member, member + 1)
        found: list[tuple[float, Callable[[int, np.ndarray, float], None]]] = []
        for crossing in self._crossings():
            if _crossed(crossing, y_lo[np.newaxis], y_hi[np.newaxis], one)[0]:
                tau = self._crossing_time(crossing, member, y_lo, t_lo, t_hi, step)
                found.append((tau, crossing.apply))
        for p, parachute in enumerate(self.deployment.parachutes):
            if parachute.open_at == "apogee" and self.deployment.due(p, t_lo, t_hi)[member]:
                tau = max(0.0, self.deployment.due_time(p, member) - t_lo)
                found.append((tau, self._canopy_opener(p)))
        return min(found, key=lambda event: event[0]) if found else None

    def _crossing_time(
        self,
        crossing: _Crossing,
        member: int,
        y_lo: np.ndarray,
        t_lo: float,
        t_hi: float,
        step: int,
    ) -> float:
        """The time after `t_lo` at which the member's state first satisfies `crossing.after`."""

        def reached(tau: float) -> bool:
            state = self._advance(member, y_lo, t_lo, t_lo + tau, step)
            return bool(crossing.after(state[np.newaxis])[0])

        return _first_true(reached, t_hi - t_lo)

    def _canopy_opener(self, p: int) -> Callable[[int, np.ndarray, float], None]:
        def open_canopy(member: int, y: np.ndarray, t: float) -> None:
            self._open_canopy(p, member, t)

        return open_canopy

    # -- integration -------------------------------------------------------------------------------

    def _advance(
        self, member: int, y: np.ndarray, t_lo: float, t_hi: float, step: int
    ) -> np.ndarray:
        """One member, free flight, from `t_lo` to `t_hi` with the canopies open now."""
        one = slice(member, member + 1)
        return self._free_step(
            y[np.newaxis],
            self.rail_direction[one],
            self.deployment.cd_area(one),
            np.ones(1, dtype=bool),
            t_lo,
            t_hi,
            step,
        )[0]

    def _free_step(
        self,
        y: np.ndarray,
        rail_direction: np.ndarray,
        cd_area: np.ndarray | None,
        live: np.ndarray,
        t_lo: float,
        t_hi: float,
        step: int,
    ) -> np.ndarray:
        """Free flight over a step, in as many equal RK4 pieces as an open canopy needs."""
        if t_hi <= t_lo:
            return y.copy()
        rhs = self.models.free(rail_direction, cd_area)
        pieces = self._pieces(y, cd_area, live, t_hi - t_lo, t_lo)
        edges = np.linspace(t_lo, t_hi, pieces + 1)
        for a, b in zip(edges[:-1], edges[1:], strict=True):
            y = _rk4(rhs, y, float(a), float(b), step)
        return y

    def _pieces(
        self, y: np.ndarray, cd_area: np.ndarray | None, live: np.ndarray, dt: float, t: float
    ) -> int:
        """How many equal pieces keep `rate * dt` under the limit; one without an open canopy.
        The rate is read at the start of the step, where the speed through the air is highest."""
        if cd_area is None:
            return 1
        air = self.surroundings.at(t, y[:, 0:3])
        rate = stiffness_rate(
            air_density_at(self.models.sources, air.altitude),
            cd_area,
            norm(y[:, 3:6] - air.v_air),
            y[:, 6],
        )
        pieces = max(
            1, math.ceil(float(np.max(rate[live], initial=0.0)) * dt / CANOPY_RATE_DT_LIMIT)
        )
        if pieces > MAX_PIECES:
            raise ModelError(
                f"the canopy is too stiff for the body: a step of {dt:g} s would need {pieces} "
                f"pieces (limit {MAX_PIECES}); check its area and drag coefficient against the "
                "mass"
            )
        return pieces


def _crossed(crossing: _Crossing, y_lo: np.ndarray, y_hi: np.ndarray, members: slice) -> np.ndarray:
    return crossing.eligible[members] & crossing.before(y_lo) & crossing.after(y_hi)


def _first_true(reached: Callable[[float], bool], span: float) -> float:
    """The time within `[0, span]`, to `EVENT_TIME_TOL_S`, at which `reached` first holds (it
    is False at 0 and True at `span`)."""
    lo, hi = 0.0, span
    while hi - lo > EVENT_TIME_TOL_S:
        mid = 0.5 * (lo + hi)
        if reached(mid):
            hi = mid
        else:
            lo = mid
    return hi


def _rk4(rhs: StepRHS, y: np.ndarray, t_lo: float, t_hi: float, step: int) -> np.ndarray:
    """One RK4 step from `t_lo` to `t_hi`; all four stages see the same `step`."""
    grid = np.array([t_lo, t_hi])
    return FixedStepRK4().integrate(lambda t, state: rhs(t, state, step), y, grid).y[:, 1, :]
