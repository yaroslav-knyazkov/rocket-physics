"""Wheel motor limits and the sharing of a wanted body torque among wheels."""

from __future__ import annotations

import numpy as np
import pytest
from wheel_helpers import pyramid

from rocket_physics.errors import ConfigError
from rocket_physics.models.actuation.reaction_wheel import (
    Wheel,
    allocate,
    axes_matrix,
    max_safe_step,
    motor_torque,
)


def test_net_torque_is_motor_torque_minus_friction() -> None:
    wheels = [Wheel(1e-3, 0.1, 500.0, friction=2e-4)]
    tau = motor_torque(wheels, np.array([0.05]), np.array([100.0]))
    assert tau == pytest.approx([0.05 - 2e-4 * 100.0])


def test_motor_torque_is_limited() -> None:
    wheels = [Wheel(1e-3, 0.1, 500.0)]
    assert motor_torque(wheels, np.array([5.0]), np.array([0.0])) == pytest.approx([0.1])
    assert motor_torque(wheels, np.array([-5.0]), np.array([0.0])) == pytest.approx([-0.1])


def test_motor_fades_over_the_last_five_percent_of_speed_only_when_speeding_up() -> None:
    wheels = [Wheel(1e-3, 0.1, 500.0)]
    halfway = np.array([500.0 * (1 - 0.025)])  # half way through the fade-out
    assert motor_torque(wheels, np.array([0.1]), halfway) == pytest.approx([0.05])
    assert motor_torque(wheels, np.array([-0.1]), halfway) == pytest.approx([-0.1])  # braking
    assert motor_torque(wheels, np.array([0.1]), np.array([400.0])) == pytest.approx([0.1])
    assert motor_torque(wheels, np.array([0.1]), np.array([500.0])) == pytest.approx([0.0])
    assert motor_torque(wheels, np.array([0.1]), np.array([600.0])) == pytest.approx([0.0])


def test_the_axis_is_normalised_and_bad_wheels_are_refused() -> None:
    assert Wheel(1e-3, 0.1, 500.0, axis=(0.0, 3.0, 4.0)).axis == pytest.approx((0.0, 0.6, 0.8))
    for bad in (dict(inertia=0.0), dict(max_torque=-1.0), dict(max_speed=0.0), dict(friction=-1.0)):
        with pytest.raises(ConfigError):
            Wheel(**{"inertia": 1e-3, "max_torque": 0.1, "max_speed": 500.0, **bad})
    with pytest.raises(ConfigError):
        Wheel(1e-3, 0.1, 500.0, axis=(0.0, 0.0, 0.0))


def test_the_safe_step_is_the_fade_out_time() -> None:
    assert max_safe_step([Wheel(2e-3, 0.1, 500.0)]) == pytest.approx(2e-3 * 0.05 * 500.0 / 0.1)


@pytest.mark.parametrize(
    "wheels",
    [
        [Wheel(1e-3, 0.1, 500.0, axis=a) for a in ((1, 0, 0), (0, 1, 0), (0, 0, 1))],
        pyramid(4),
    ],
    ids=["three orthogonal", "four pyramid"],
)
def test_allocation_gives_the_wanted_torque(wheels: list[Wheel]) -> None:
    wanted = np.array([0.01, -0.02, 0.03])
    u = allocate(wheels, wanted)
    assert -axes_matrix(wheels) @ u == pytest.approx(wanted, abs=1e-15)


def test_a_limited_allocation_keeps_the_direction() -> None:
    wheels = pyramid(4)
    wanted = np.array([0.4, -0.2, 0.3])  # far more than the wheels can do
    u = allocate(wheels, wanted)
    made = -axes_matrix(wheels) @ u
    assert np.max(np.abs(u)) == pytest.approx(0.1)
    assert np.cross(made, wanted) == pytest.approx(np.zeros(3), abs=1e-15)
    assert made @ wanted > 0.0
    assert np.linalg.norm(made) < np.linalg.norm(wanted)


def test_with_too_few_axes_the_part_that_cannot_be_made_is_dropped() -> None:
    wheels = [Wheel(1e-3, 0.1, 500.0, axis=a) for a in ((1, 0, 0), (0, 1, 0))]
    made = -axes_matrix(wheels) @ allocate(wheels, np.array([0.01, 0.02, 0.03]))
    assert made == pytest.approx([0.01, 0.02, 0.0])
