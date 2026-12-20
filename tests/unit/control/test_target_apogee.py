"""The demo controller: the opening that, held, ends the climb exactly at the target."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from rocket_physics.control.target_apogee import (
    CoastModel,
    StartAhead,
    TargetApogee,
    coast,
    coast_gain,
)
from rocket_physics.errors import ConfigError
from rocket_physics.estimation.vertical import VerticalEstimate

G = 9.80665
RHO, MASS, AREA = 1.1, 8.0, 0.008


def _model(slope: float = 0.5, **changes: object) -> CoastModel:
    model = CoastModel(
        mass=MASS,
        reference_area=AREA,
        gravity=G,
        max_extension=1.0,
        density=lambda h: RHO,
        speed_of_sound=lambda h: 340.0,
        drag_coefficient=lambda mach, ext: 0.6 + slope * ext,
    )
    return replace(model, **changes)


def _estimate(height: float, speed: float) -> VerticalEstimate:
    return VerticalEstimate(0.0, height, speed, 1.0, 1.0)


def _k(extension: float, slope: float = 0.5) -> float:
    return RHO * AREA * (0.6 + slope * extension) / (2.0 * MASS)


def test_coast_gain_matches_the_ode_and_the_vacuum_limit() -> None:
    v0, k = 200.0, 2e-3
    rhs = lambda t, y: [y[1], -G - k * y[1] * abs(y[1])]  # noqa: E731
    top = lambda t, y: y[1]  # noqa: E731
    top.terminal = True  # type: ignore[attr-defined]
    solved = solve_ivp(rhs, (0.0, 60.0), [0.0, v0], events=top, rtol=1e-11, atol=1e-11)
    assert coast_gain(v0, k, G) == pytest.approx(solved.y[0, -1], rel=1e-8)
    assert coast_gain(v0, 0.0, G) == pytest.approx(v0**2 / (2 * G), rel=1e-12)
    assert coast_gain(v0, 1e-12, G) == pytest.approx(v0**2 / (2 * G), rel=1e-6)


def test_the_opening_held_ends_exactly_at_the_target() -> None:
    height, speed, target = 300.0, 180.0, 1300.0
    free = height + coast_gain(speed, _k(0.0), G)
    assert free > target + 50.0  # the brakes are needed (free 1417 m, fully open 1208 m)
    ext = TargetApogee(target, _model())(_estimate(height, speed))
    assert 0.0 < ext < 1.0
    assert height + coast_gain(speed, _k(ext), G) == pytest.approx(target, abs=1e-6)


def test_a_target_above_the_free_apogee_never_opens() -> None:
    free = 300.0 + coast_gain(180.0, _k(0.0), G)
    assert TargetApogee(free + 10.0, _model())(_estimate(300.0, 180.0)) == 0.0


def test_a_target_below_what_full_brakes_reach_opens_fully() -> None:
    assert TargetApogee(1000.0, _model())(_estimate(300.0, 180.0)) == 1.0


def test_above_the_target_it_opens_fully() -> None:
    assert TargetApogee(100.0, _model())(_estimate(300.0, 50.0)) == 1.0


def test_a_brake_whose_drag_falls_with_the_opening_is_refused() -> None:
    with pytest.raises(ConfigError, match="grow"):
        TargetApogee(500.0, _model(slope=-0.1))


def test_coast_follows_the_ode_with_frozen_drag() -> None:
    estimate, ext, duration = _estimate(300.0, 180.0), 0.4, 3.0
    k = _k(ext)
    rhs = lambda t, y: [y[1], -G - k * y[1] * abs(y[1])]  # noqa: E731
    solved = solve_ivp(rhs, (0.0, duration), [300.0, 180.0], rtol=1e-11, atol=1e-11)
    later = coast(estimate, _model(), ext, duration)
    assert later.height == pytest.approx(solved.y[0, -1], rel=1e-9)
    assert later.speed == pytest.approx(solved.y[1, -1], rel=1e-9)
    assert later.time == pytest.approx(duration)


def test_coast_stops_at_the_apogee() -> None:
    later = coast(_estimate(300.0, 20.0), _model(), 0.0, 10.0)
    assert later.speed == 0.0
    assert later.height == pytest.approx(300.0 + coast_gain(20.0, _k(0.0), G), rel=1e-12)


def test_start_ahead_hands_the_controller_the_estimate_of_the_moment_it_arrives() -> None:
    seen: list[VerticalEstimate] = []

    def controller(estimate: VerticalEstimate) -> float:
        seen.append(estimate)
        return 0.0

    ahead = StartAhead(controller, _model(), latency=0.3, active_command=lambda: 0.25)
    ahead(_estimate(300.0, 180.0))
    expected = coast(_estimate(300.0, 180.0), _model(), 0.25, 0.3)
    assert seen[0] == expected
    assert math.isclose(seen[0].time, 0.3)
    assert np.isfinite(seen[0].height)
