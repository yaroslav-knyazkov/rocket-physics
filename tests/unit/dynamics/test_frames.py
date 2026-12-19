"""dynamics/frames.py: the rail direction in the launch-site axes (North, East, Down)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from rocket_physics.dynamics.frames import rail_direction_ned


def test_vertical_rail_points_straight_up_with_no_horizontal_part() -> None:
    np.testing.assert_array_equal(rail_direction_ned(90.0, 133.0), [0.0, 0.0, -1.0])


def test_horizontal_rail_due_east_points_east() -> None:
    np.testing.assert_allclose(rail_direction_ned(0.0, 90.0), [0.0, 1.0, 0.0], atol=1e-15)


def test_an_inclined_rail_is_a_unit_vector_with_the_given_angles() -> None:
    north, east, down = rail_direction_ned(84.0, 133.0)
    assert math.sqrt(north**2 + east**2 + down**2) == pytest.approx(1.0, abs=1e-15)
    assert math.degrees(math.asin(-down)) == pytest.approx(84.0, abs=1e-12)
    assert math.degrees(math.atan2(east, north)) == pytest.approx(133.0, abs=1e-12)
