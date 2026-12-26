"""The march reads the state through the layout of its `Dynamics`: extra columns are carried,
`after_step` runs once per accepted step (never inside RK4 stages), `StepStart.rates()` is the full
`dy/dt`. A test double adds one column (`tag`, `d tag/dt = 1`) to the point mass."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import pytest
from flight_helpers import FlatGravity

from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.dynamics.models import PointMass, rest_state
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.dynamics.translational import ForceSources, StepRHS
from rocket_physics.errors import ConfigError
from rocket_physics.simulations.flight import run_flight
from rocket_physics.simulations.march import FlightModels, StepStart, march
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.state import State

FRAME = LaunchFrame(earth="flat", latitude=39.0, elevation=0.0)
RAIL = np.tile(rail_direction_ned(90.0, 0.0), (1, 1))
TAGGED = State(kind="point", fields=(("pos", 3), ("vel", 3), ("mass", 1), ("tag", 1)), n_state=8)


@dataclass
class TaggedPointMass:
    """The point mass plus a column that grows at one unit per second; counts `after_step` calls."""

    calls: list[int] = field(default_factory=list)
    layout: State = TAGGED

    def free_rhs(self, sources, mass_flow_rate, rail_direction, chute_cd_area) -> StepRHS:  # type: ignore[no-untyped-def]
        inner = PointMass().free_rhs(sources, mass_flow_rate, rail_direction, chute_cd_area)

        def rhs(t: float, y: np.ndarray, step: int) -> np.ndarray:
            dy = np.zeros_like(y)
            dy[:, :7] = inner(t, y[:, :7], step)
            dy[:, 7] = 1.0
            return dy

        return rhs

    def on_rail_state(self, r_rail: np.ndarray, rail_direction: np.ndarray) -> np.ndarray:
        y = np.zeros((r_rail.shape[0], 8))
        y[:, :7] = PointMass().on_rail_state(r_rail, rail_direction)
        return y

    def after_step(self, y: np.ndarray) -> np.ndarray:
        self.calls.append(y.shape[0])
        return y

    def at_rest(self, y: np.ndarray, mass: float, down: float) -> np.ndarray:
        return rest_state(self.layout, y, mass, down)

    def world(self, sources):  # type: ignore[no-untyped-def]
        return sources

    def body_axes(self, y, dy, v_rel, rail_direction, on_rail, released):  # type: ignore[no-untyped-def]
        return PointMass().body_axes(y[:, :7], dy[:, :7], v_rel, rail_direction, on_rail, released)

    def canopy_open(self, y: np.ndarray) -> np.ndarray:
        return y

    def check_step(self, sources, t, y, dt) -> None:  # type: ignore[no-untyped-def]
        """Nothing to check."""

    def aux(self, sources, t, y, released) -> dict[str, np.ndarray]:  # type: ignore[no-untyped-def]
        return {}


def _models(dynamics) -> FlightModels:  # type: ignore[no-untyped-def]
    sources = ForceSources(
        Surroundings(FRAME, FlatGravity(), None),
        thrust=lambda t: 0.0,
        drag=lambda t, h, v: 0.0,
        extra_forces=(),
    )
    return FlightModels(sources, lambda t: 0.0, 0.0, dynamics)


def _y0(n_state: int = 8) -> np.ndarray:
    y0 = np.zeros((1, n_state))
    y0[0, 2] = -100.0  # 100 m up, at rest: falls
    y0[0, 6] = 2.0
    return y0


def test_extra_columns_are_integrated_and_held_at_touchdown() -> None:
    t = np.linspace(0.0, 10.0, 101)
    flown = march(_y0(), t, _models(TaggedPointMass()), RAIL, None)
    assert flown.y.shape[2] == 8
    assert flown.landed[0]
    # touchdown is at sqrt(2 h / g) = 4.5 s; the tag stops growing there, the run ends with it
    assert flown.events[-1].kind == "ground_impact"
    assert flown.events[-1].time == pytest.approx(np.sqrt(200.0 / 9.80665), abs=1e-6)
    assert flown.y[0, -1, 7] == pytest.approx(flown.events[-1].time, abs=1e-6)


def test_after_step_runs_once_per_accepted_step_and_not_per_stage() -> None:
    dynamics = TaggedPointMass()
    t = np.linspace(0.0, 1.0, 11)  # ten steps, no event (falls 4.9 m of 100)
    march(_y0(), t, _models(dynamics), RAIL, None)
    assert len(dynamics.calls) == 10


def test_step_start_rates_are_the_full_derivative_and_acceleration_is_its_velocity_part() -> None:
    seen: list[StepStart] = []
    t = np.linspace(0.0, 0.2, 3)
    flown = march(_y0(), t, _models(TaggedPointMass()), RAIL, None, before_step=seen.append)
    assert flown.y.shape[1] == 3
    start = seen[0]
    rates = start.rates()
    assert rates.shape == (1, 8)
    np.testing.assert_allclose(rates[0, 3:6], [0.0, 0.0, 9.80665])
    assert rates[0, 7] == 1.0
    assert np.array_equal(start.acceleration(), rates[:, 3:6])


def test_rates_on_the_rail_are_along_the_rail() -> None:
    sources = ForceSources(
        Surroundings(FRAME, FlatGravity(), None),
        thrust=lambda t: 200.0,
        drag=lambda t, h, v: 0.0,
        extra_forces=(),
    )
    models = FlightModels(sources, lambda t: 0.1, 0.0, TaggedPointMass())
    y0 = np.zeros((1, 8))
    y0[0, 6] = 5.0
    seen: list[StepStart] = []
    march(y0, np.linspace(0.0, 0.1, 3), models, RAIL, 5.0, before_step=seen.append)
    rates = seen[0].rates()
    up = (200.0 - 5.0 * 9.80665) / 5.0
    np.testing.assert_allclose(rates[0, 3:6], [0.0, 0.0, -up], rtol=1e-12)
    assert rates[0, 6] == pytest.approx(-0.1)
    assert rates[0, 7] == 0.0  # nothing integrates the extra column on the rail


def test_run_flight_refuses_a_state_that_does_not_fit_the_layout() -> None:
    with pytest.raises(ConfigError, match="columns"):
        run_flight(
            FRAME,
            np.zeros((1, 14)),
            np.linspace(0.0, 1.0, 11),
            rail_direction=RAIL,
            rail_length=None,
            gravity=FlatGravity(),
            thrust=lambda t: 0.0,
            drag=lambda t, h, v: 0.0,
            mass_flow_rate=lambda t: 0.0,
        )


def test_run_flight_flies_a_custom_dynamics_and_records_its_layout() -> None:
    dynamics = TaggedPointMass()
    result = run_flight(
        FRAME,
        _y0(),
        np.linspace(0.0, 10.0, 101),
        rail_direction=RAIL,
        rail_length=None,
        gravity=FlatGravity(),
        thrust=lambda t: 0.0,
        drag=lambda t, h, v: 0.0,
        mass_flow_rate=lambda t: 0.0,
        dynamics=dynamics,
    )
    assert result.trajectory.layout == TAGGED
    assert result.trajectory.y.shape[2] == 8
    assert result.landings[0] is not None
