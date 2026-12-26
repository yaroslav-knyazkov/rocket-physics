"""`simulations/march.py` -- L3: the step loop of a flight.

The state is read through the layout of the flight's `Dynamics` (`dynamics/models.py`): the loop
knows the `pos`, `vel` and `mass` columns and carries every other column along, so the events,
the landing, the hold-down and the canopies need no code per model.

Every member starts on the rail if it starts on the pad, and leaves it once its travel reaches
`rail_length`. A flying member meets four kinds of event: apogee (the Down velocity turns from up
to down), a canopy opening (at a height on the way down, or `delay` after apogee) and touch-down
(the height above the pad reaches zero on the way down). The step in which an event happens is cut
at the event time, found by bisection, so the output grid does not change. After touch-down a
member stays at rest on the ground, and the run ends once every member has landed.

An open canopy makes the equations stiff: an explicit step is only stable while
`rho C_D S V / m * dt` is small, so a step with an open canopy is cut into equal pieces until it
is (`_free_step`), and refused if that takes more than `MAX_PIECES`.

A member on the ground that the forces do not lift stays where it is (like one held on the rail),
or lands there if it still moves along the ground; a member released from the rail goes through
the same event handling as any free member.

Random forces are drawn by the caller once per step: every RHS call receives the step index and
the four RK4 stages of a step (and the pieces of a cut step) share it.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from rocket_physics.config.recovery import Parachute
from rocket_physics.dynamics.axis import norm
from rocket_physics.dynamics.models import Dynamics, PointMass
from rocket_physics.dynamics.parachute import stiffness_rate
from rocket_physics.dynamics.rail import (
    make_rail_rhs,
    starts_on_rail,
    to_rail_state,
)
from rocket_physics.dynamics.translational import (
    ForceSources,
    ModelOutput,
    StepRHS,
    canopy_density,
)
from rocket_physics.errors import ModelError, StepFailure
from rocket_physics.numerics.rk4 import FixedStepRK4
from rocket_physics.simulations.deployment import Deployment
from rocket_physics.types.state import point_state
from rocket_physics.types.trajectory import Event

#: Bisection tolerance (s) of an event time; the residual position error is this times the speed
#: (~1e-11 m).
EVENT_TIME_TOL_S = 1e-12

#: How far from a jump time (s) the steps on either side stop; the state is carried across it.
JUMP_GAP_S = 1e-12

#: Events of a flying member (found by bisection) closer in time than this (a few bisection
#: tolerances) happen at the same instant. Not the same as the task times of a control loop.
SAME_EVENT_TIME_S = 1e-11

#: A step with an open canopy is cut until `rho C_D S V / m * dt` is below this. RK4 is stable up
#: to about 2.8; this keeps the error of the fast decay after an instant opening near 1e-5.
CANOPY_RATE_DT_LIMIT = 0.25

#: The most pieces a step may be cut into; beyond it the canopy is too heavy for the body.
MAX_PIECES = 10_000

#: The velocity columns: the point-mass columns come first in every layout.
_VEL = point_state().slices["vel"]


@dataclass(frozen=True)
class FlightModels:
    """Builds the RHS of either phase for the rail directions of some members."""

    sources: ForceSources
    mass_flow_rate: Callable[[float], ModelOutput]
    rail_friction: float = 0.0
    dynamics: Dynamics = field(default_factory=PointMass)

    def free(self, rail_direction: np.ndarray, chute_cd_area: np.ndarray | None = None) -> StepRHS:
        return self.dynamics.free_rhs(
            self.sources, self.mass_flow_rate, rail_direction, chute_cd_area
        )

    def rail(self, rail_direction: np.ndarray) -> StepRHS:
        return make_rail_rhs(self.sources, self.mass_flow_rate, rail_direction, self.rail_friction)


@dataclass(frozen=True)
class MarchResult:
    """States `(N, K, n_state)` at the `K` samples the run reached, whether each member is on the
    rail at each sample `(N, K)`, each member's rail exit speed `(N,)` (NaN for a member that never
    was on the rail or never left it), the events, the velocity at touch-down
    `(N, 3)` (NaN for a member that did not land), and `C_D S` of the open canopies at each
    sample `(N, K)`, zero while none is open."""

    t: np.ndarray
    y: np.ndarray
    on_rail: np.ndarray
    exit_speed: np.ndarray
    events: tuple[Event, ...]
    touchdown_velocity: np.ndarray
    chute_cd_area: np.ndarray

    @property
    def landed(self) -> np.ndarray:
        return ~np.isnan(self.touchdown_velocity[:, 0])


@dataclass(frozen=True)
class StepStart:
    """The true state of the members at the start of a step, for a control loop. `rates()` is the
    true `dy/dt` of each member from the flight's own equations (zero velocity and acceleration
    while held on the pad), shape `(N, n_state)`; `acceleration()` is its velocity part `dv/dt`,
    shape `(N, 3)`."""

    t: float
    y: np.ndarray
    on_rail: np.ndarray
    rates: Callable[[], np.ndarray]
    #: `(N,)`: the member's first canopy has opened (a rigid body then follows the zero-roll frame).
    attitude_released: np.ndarray | None = None

    def acceleration(self) -> np.ndarray:
        return self.rates()[:, _VEL]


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
    jump_times: tuple[float, ...] = (),
    before_step: Callable[[StepStart], None] | None = None,
    stop_at_apogee: bool = False,
) -> MarchResult:
    """Fly the members over `t_grid`. At a jump time (burnout: the mass flow switches off) the
    equations jump, so a step that ends there is integrated to just before it and one that starts
    there from just after it; each step then sees one side of the jump only. `before_step` is
    called at the start of every step, never inside one (a control loop changes its command
    there, so every stage of a step sees the same command). With `stop_at_apogee` the run ends
    at the end of the step in which every member has passed its apogee (or landed)."""
    return _March(
        y0,
        t_grid,
        models,
        rail_direction,
        rail_length,
        parachutes,
        jump_times,
        before_step,
        stop_at_apogee,
    ).run()


class _March:
    def __init__(
        self,
        y0: np.ndarray,
        t_grid: np.ndarray,
        models: FlightModels,
        rail_direction: np.ndarray,
        rail_length: float | None,
        parachutes: tuple[Parachute, ...],
        jump_times: tuple[float, ...],
        before_step: Callable[[StepStart], None] | None,
        stop_at_apogee: bool = False,
    ) -> None:
        n_members = y0.shape[0]
        self.stop_at_apogee = stop_at_apogee
        self.t_grid, self.models, self.jump_times = t_grid, models, jump_times
        self.before_step = before_step
        self.rail_direction, self.rail_length = rail_direction, rail_length
        self.surroundings = models.sources.surroundings
        self.pad_altitude = float(self.surroundings.altitude(np.zeros((1, 3)))[0])
        self.dynamics = models.dynamics
        columns = self.dynamics.layout.slices
        self._pos, self._vel = columns["pos"], columns["vel"]
        self._mass = columns["mass"].start
        self._v_down = self._vel.start + 2  # NED: Down is the last of the three
        self.deployment = Deployment(parachutes, n_members)

        self.on_rail = (
            starts_on_rail(y0, rail_direction)
            if rail_length is not None
            else np.zeros(n_members, dtype=bool)
        )
        self.landed = np.zeros(n_members, dtype=bool)
        self.attitude_released = np.zeros(n_members, dtype=bool)  # a rigid body under a canopy
        self.apogee_seen = np.zeros(n_members, dtype=bool)
        self.rest = np.zeros_like(y0)  # the state of a landed member
        self.touchdown_velocity = np.full((n_members, 3), np.nan)
        self.exit_speed = np.full(n_members, np.nan)
        self.events: list[Event] = []

        self.y = np.empty((n_members, t_grid.shape[0], y0.shape[1]))
        self.y[:, 0, :] = y0
        self.on_rail_log = np.empty((n_members, t_grid.shape[0]), dtype=bool)
        self.on_rail_log[:, 0] = self.on_rail
        # Column 0 stays zero: a canopy opens at apogee or on the way down through a height, never
        # before the first step, whatever the start state.
        self.chute_cd_area_log = np.zeros((n_members, t_grid.shape[0]))

    # -- the loop --------------------------------------------------------------------------------

    def run(self) -> MarchResult:
        last = self.t_grid.shape[0] - 1
        for step in range(last):
            t_lo, t_hi = float(self.t_grid[step]), float(self.t_grid[step + 1])
            if t_lo in self.jump_times:
                t_lo += JUMP_GAP_S
            if t_hi in self.jump_times:
                t_hi -= JUMP_GAP_S
            if self.before_step is not None:
                self.before_step(self._step_start(step, t_lo))
            self.y[:, step + 1, :] = self._step(step, t_lo, t_hi)
            self.on_rail_log[:, step + 1] = self.on_rail
            open_canopies = self.deployment.cd_area()
            if open_canopies is not None:
                self.chute_cd_area_log[:, step + 1] = open_canopies
            if self.landed.all() or (
                self.stop_at_apogee and (self.apogee_seen | self.landed).all()
            ):
                last = step + 1
                break
        return MarchResult(
            t=self.t_grid[: last + 1],
            y=self.y[:, : last + 1],
            on_rail=self.on_rail_log[:, : last + 1],
            exit_speed=self.exit_speed,
            events=tuple(sorted(self.events, key=lambda e: (e.time, e.index))),
            touchdown_velocity=self.touchdown_velocity,
            chute_cd_area=self.chute_cd_area_log[:, : last + 1],
        )

    def _step_start(self, step: int, t_lo: float) -> StepStart:
        current = self.y[:, step, :].copy()

        def rates() -> np.ndarray:
            if self.on_rail.all():
                return self._rail_rates(t_lo, current, step)
            free = self.models.free(self.rail_direction, self.deployment.cd_area())
            return free(t_lo, current, step)

        return StepStart(t_lo, current, self.on_rail.copy(), rates, self.attitude_released.copy())

    def _rail_rates(self, t: float, y: np.ndarray, step: int) -> np.ndarray:
        """`dy/dt` of members on the rail: they move along it, the other columns do not change."""
        rail = self.models.rail(self.rail_direction)
        s_dot, s_ddot, mass_rate = rail(t, to_rail_state(y, self.rail_direction), step).T
        rates = np.zeros_like(y)
        rates[:, self._pos] = s_dot[:, np.newaxis] * self.rail_direction
        rates[:, self._vel] = s_ddot[:, np.newaxis] * self.rail_direction
        rates[:, self._mass] = mass_rate
        return rates

    def _step(self, step: int, t_lo: float, t_hi: float) -> np.ndarray:
        current = self.y[:, step, :]
        flying = ~self.on_rail & ~self.landed
        if flying.any():
            self.dynamics.check_step(self.models.sources, t_lo, current[flying], t_hi - t_lo)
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
        busy = self._has_event(current, nxt, t_lo, t_hi) | self._grounded(current)
        for member in np.flatnonzero(flying & busy):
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
        nxt[self.on_rail] = self.dynamics.on_rail_state(r, self.rail_direction)[self.on_rail]
        for member in np.flatnonzero(self.on_rail & (r[:, 0] >= self.rail_length)):
            nxt[member] = self._release(int(member), current[member], t_lo, t_hi, step)
            self.on_rail[member] = False

    def _release(
        self, member: int, y_lo: np.ndarray, t_lo: float, t_hi: float, step: int
    ) -> np.ndarray:
        """One member whose travel passes `rail_length` within the step: bisect the release time
        on the rail RHS, then fly the rest of the step like any free member (it may have events
        of its own). Returns the state at `t_hi`."""
        assert self.rail_length is not None
        one = slice(member, member + 1)
        rail_rhs = self.models.rail(self.rail_direction[one])
        r_lo = to_rail_state(y_lo[np.newaxis], self.rail_direction[one])

        def rail_state_after(tau: float) -> np.ndarray:
            return _rk4(rail_rhs, r_lo, t_lo, t_lo + tau, step)

        tau = _first_true(lambda s: rail_state_after(s)[0, 0] >= self.rail_length, t_hi - t_lo)
        r_release = rail_state_after(tau)
        y_release = self.dynamics.on_rail_state(r_release, self.rail_direction[one])
        self.exit_speed[member] = r_release[0, 1]
        self.events.append(Event(time=t_lo + tau, index=member, kind="rail_exit"))
        if t_hi - (t_lo + tau) > 0.0:
            return self._fly_member(member, y_release[0], t_lo + tau, t_hi, step)
        return y_release[0]

    # -- events of a flying member -----------------------------------------------------------------

    def _height(self, y: np.ndarray) -> np.ndarray:
        """Height above the pad (flat ground at the pad's height), per row of `y`."""
        return self.surroundings.altitude(y[:, self._pos]) - self.pad_altitude

    def _crossings(self) -> list[_Crossing]:
        """In the order they win a tie: apogee, canopies at a height, touch-down."""
        crossings = [
            _Crossing(
                eligible=~self.apogee_seen,
                before=lambda y: y[:, self._v_down] < 0.0,
                after=lambda y: y[:, self._v_down] >= 0.0,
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
        self.events.append(Event(time=t, index=member, kind="parachute_open", canopy=p + 1))

    def _release_attitude(self, member: int, y: np.ndarray, t: float) -> np.ndarray:
        """A rigid body whose first canopy has just opened continues as a point mass: the model
        drops its body rate, and the log says so. Nothing happens to a point mass."""
        if (
            self.attitude_released[member]
            or self.deployment.cd_area(slice(member, member + 1)) is None
        ):
            return y
        self.attitude_released[member] = True
        if "quat" not in self.dynamics.layout.slices:
            return y
        self.events.append(Event(time=t, index=member, kind="attitude_released"))
        return self.dynamics.canopy_open(y)

    def _land(self, member: int, y: np.ndarray, t: float) -> None:
        """Touch-down: the member rests where it hit, on the ground plane (Down = 0 at the pad)."""
        self.landed[member] = True
        self.touchdown_velocity[member] = y[self._vel]
        self.rest[member] = self.dynamics.at_rest(y, y[self._mass], 0.0)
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
        """One member through (the rest of) a step: fly to the first event, apply it, and go on from
        there, until the end of the step or touch-down. Every free member is flown this way when
        an event may happen in its step, including a member just released from the rail."""
        while True:
            y_hi = self._advance(member, y, t_lo, t_hi, step)
            if self._grounded(y[np.newaxis])[0] and self._height(y_hi[np.newaxis])[0] <= 0.0:
                if np.any(y[self._vel] != 0.0):  # still moving along the ground: it lands here
                    self._land(member, y, t_lo)
                    return self.rest[member]
                return self._held(y, y_hi)
            events = self._first_events(member, y, y_hi, t_lo, t_hi, step)
            if not events:
                return y_hi
            tau = min(tau for tau, _ in events)
            y = self._advance(member, y, t_lo, t_lo + tau, step)
            t_lo += tau
            for _, apply in events:
                apply(member, y, t_lo)
            y = self._release_attitude(member, y, t_lo)
            if self.landed[member]:
                return self.rest[member]
            if t_lo >= t_hi:
                return y

    def _grounded(self, y: np.ndarray) -> np.ndarray:
        """Members at or below the pad that are not moving up (they are on the ground)."""
        return (self._height(y) <= 0.0) & (y[:, self._v_down] >= 0.0)

    def _held(self, y: np.ndarray, y_hi: np.ndarray) -> np.ndarray:
        """A member on the ground that the forces do not lift: it stays put (the mass still
        changes), like a member held on the rail. It is not a landing."""
        return self.dynamics.at_rest(y, y_hi[self._mass], y[self._pos][2])

    def _first_events(
        self, member: int, y_lo: np.ndarray, y_hi: np.ndarray, t_lo: float, t_hi: float, step: int
    ) -> list[tuple[float, Callable[[int, np.ndarray, float], None]]]:
        """The earliest event of the member in the step, as its time after `t_lo` and what to
        apply, together with every event at the same instant (equal heights, an apogee canopy due
        at the moment another one opens or at touch-down). They cannot be found one after the
        other: once the first is applied the member is already past the others' threshold. A
        touch-down comes last, so the canopies that open at it are logged first. Empty if none."""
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
        if not found:
            return []
        first = min(tau for tau, _ in found)
        same = [event for event in found if event[0] <= first + SAME_EVENT_TIME_S]
        return sorted(same, key=lambda event: event[1] == self._land)  # stable: land goes last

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
        """Free flight over a step. With an open canopy the step is cut into equal RK4 pieces so
        that `rate * piece` stays under the limit, the rate read at the start of the step and at
        the end of every piece: a speed that grows during the step (an opening from rest, thrust,
        wind) shows up at the end of a piece, and the step is then redone with more pieces."""
        if t_hi <= t_lo:
            return y.copy()
        rhs = self.models.free(rail_direction, cd_area)
        if cd_area is None:
            return self.dynamics.after_step(_rk4(rhs, y, t_lo, t_hi, step))
        dt = t_hi - t_lo
        pieces = self._check_pieces(
            math.ceil(self._worst_rate(y, cd_area, live, t_lo) * dt / CANOPY_RATE_DT_LIMIT), dt
        )
        with np.errstate(over="ignore", invalid="ignore"):  # a too-coarse piece may blow up
            while True:
                flown, worst = self._fly_pieces(rhs, y, cd_area, live, t_lo, t_hi, pieces, step)
                if flown is not None:
                    return flown
                needed = math.ceil(worst * dt / CANOPY_RATE_DT_LIMIT) if math.isfinite(worst) else 0
                pieces = self._check_pieces(max(2 * pieces, needed), dt)

    def _fly_pieces(
        self,
        rhs: StepRHS,
        y: np.ndarray,
        cd_area: np.ndarray,
        live: np.ndarray,
        t_lo: float,
        t_hi: float,
        pieces: int,
        step: int,
    ) -> tuple[np.ndarray | None, float]:
        """Fly the step in `pieces` equal pieces. Returns `(state, 0)`, or `(None, worst rate)` as
        soon as a piece ends with `rate * piece` over the limit (or in a non-finite state)."""
        edges = np.linspace(t_lo, t_hi, pieces + 1)
        piece = (t_hi - t_lo) / pieces
        for a, b in zip(edges[:-1], edges[1:], strict=True):
            try:
                y = self.dynamics.after_step(_rk4(rhs, y, float(a), float(b), step))
            except StepFailure:
                return None, math.inf
            worst = self._worst_rate(y, cd_area, live, float(b))
            if not worst * piece <= CANOPY_RATE_DT_LIMIT:  # also true for NaN
                return None, worst
        return y, 0.0

    def _worst_rate(self, y: np.ndarray, cd_area: np.ndarray, live: np.ndarray, t: float) -> float:
        """The largest `rho C_D S V / m` over the live members, `V` the speed through the air."""
        air = self.surroundings.at(t, y[:, self._pos])
        atmosphere = self.models.sources.atmosphere
        rate = stiffness_rate(
            canopy_density(None if atmosphere is None else atmosphere.state(air.altitude)),
            cd_area,
            norm(y[:, self._vel] - air.v_air),
            y[:, self._mass],
        )
        return float(np.max(rate[live], initial=0.0))

    @staticmethod
    def _check_pieces(pieces: int, dt: float) -> int:
        """`pieces` (at least 1), or `ModelError` if a step of `dt` needs more than the limit."""
        pieces = max(1, pieces)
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
