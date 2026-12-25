"""The rate-limited actuator and the held command that drives it."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.control.held import HeldCommand
from rocket_physics.models.actuation.rate_limited import RateLimited
from rocket_physics.models.protocols import ActuationModel


def test_it_fits_the_actuation_protocol() -> None:
    assert isinstance(RateLimited(2.0), ActuationModel)


def test_full_travel_at_two_per_second_takes_exactly_half_a_second() -> None:
    brake = HeldCommand(RateLimited(2.0))
    brake.set(0.0, 1.0)
    assert brake.at(0.25) == pytest.approx(0.5, abs=1e-15)
    assert brake.at(0.5) == 1.0
    assert brake.at(3.0) == 1.0


def test_reversing_halfway_is_continuous() -> None:
    brake = HeldCommand(RateLimited(2.0))
    brake.set(1.0, 1.0)
    halfway = brake.at(1.25)
    brake.set(1.25, 0.0)
    assert brake.at(1.25) == halfway
    assert brake.at(1.3) == pytest.approx(halfway - 0.1)
    assert brake.at(2.0) == 0.0


def test_the_command_and_the_position_stay_inside_the_limits() -> None:
    actuator = RateLimited(2.0, lower=0.0, upper=0.8)
    assert actuator.position(0.0, 5.0, 10.0) == 0.8
    assert actuator.position(0.5, -5.0, 10.0) == 0.0
    brake = HeldCommand(actuator, start=0.3)
    assert brake.at(7.0) == 0.3  # nothing commanded: it stays where it started


def test_position_works_on_arrays() -> None:
    out = RateLimited(1.0).position(
        np.array([0.0, 1.0]), np.array([1.0, 0.0]), np.array([0.25, 2.0])
    )
    assert out == pytest.approx([0.25, 0.0])
