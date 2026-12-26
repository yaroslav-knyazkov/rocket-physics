"""`PointMass`: the `Dynamics` of the point mass is today's RHS behind the seam, and does nothing
extra to the state (architecture-dof-ekf §3.4)."""

from __future__ import annotations

import numpy as np
from flight_helpers import FlatGravity

from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.dynamics.models import PointMass
from rocket_physics.dynamics.rail import from_rail_state
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.dynamics.translational import ForceSources, make_point_rhs
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.state import point_state

RAIL = np.tile(rail_direction_ned(80.0, 20.0), (2, 1))


def _sources() -> ForceSources:
    frame = LaunchFrame(earth="flat", latitude=39.0, elevation=0.0)
    return ForceSources(
        Surroundings(frame, FlatGravity(), None),
        thrust=lambda t: 100.0,
        drag=lambda t, h, v: 0.02 * np.asarray(v) ** 2,
        extra_forces=(),
    )


def _state() -> np.ndarray:
    return np.array(
        [[0.0, 0.0, -100.0, 10.0, 2.0, -50.0, 5.0], [1.0, 2.0, -300.0, -3.0, 4.0, -70.0, 6.0]]
    )


def test_the_point_mass_layout_is_the_seven_column_one() -> None:
    assert PointMass().layout == point_state()


def test_free_rhs_is_the_point_mass_rhs() -> None:
    sources, y = _sources(), _state()
    ours = PointMass().free_rhs(sources, lambda t: 0.1, RAIL, None)(0.5, y, 0)
    theirs = make_point_rhs(sources, lambda t: 0.1, RAIL, None)(0.5, y, 0)
    assert np.array_equal(ours, theirs)


def test_after_step_leaves_the_state_alone() -> None:
    y = _state()
    assert PointMass().after_step(y) is y


def test_on_rail_state_is_position_and_velocity_along_the_rail() -> None:
    r = np.array([[1.5, 20.0, 5.0], [0.0, 0.0, 6.0]])
    assert np.array_equal(PointMass().on_rail_state(r, RAIL), from_rail_state(r, RAIL))


def test_at_rest_stops_the_member_at_the_given_depth_with_the_given_mass() -> None:
    y = _state()[0]
    rest = PointMass().at_rest(y, mass=4.5, down=0.0)
    np.testing.assert_array_equal(rest, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 4.5])
    assert y[3] == 10.0  # the input is not changed
