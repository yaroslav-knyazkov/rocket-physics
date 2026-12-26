"""B3-D1: the tail-first warning looks at free flight with a real airspeed only; the rest sample
on the rail (horizontal wind, zero speed, alpha_total = 90 degrees) must not trigger it."""

from __future__ import annotations

import math
import warnings

import numpy as np
import pytest

from rocket_physics.simulations.flight import _warn_about_the_body


def _aux(alpha: list[float], pressure: list[float]) -> dict[str, np.ndarray]:
    return {
        "static_margin": np.full((1, len(alpha)), 2.0),
        "alpha_total": np.array([alpha]),
        "dynamic_pressure": np.array([pressure]),
    }


def test_a_90_degree_angle_at_rest_on_the_rail_is_not_a_warning() -> None:
    aux = _aux(
        [math.pi / 2 + 1e-15, 0.3, 0.1], [20.0, 50.0, 90.0]
    )  # the wind blows on the rocket at rest on the rail
    on_rail = np.array([[True, False, False]])
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        _warn_about_the_body(aux, on_rail)


def test_a_90_degree_angle_off_the_rail_at_zero_speed_is_not_a_warning() -> None:
    aux = _aux([0.2, math.pi / 2 + 1e-15], [50.0, 0.0])
    on_rail = np.array([[False, False]])
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        _warn_about_the_body(aux, on_rail)


def test_flying_tail_first_at_speed_still_warns() -> None:
    aux = _aux([0.2, 2.0], [50.0, 300.0])
    on_rail = np.array([[True, False]])
    with pytest.warns(UserWarning, match="tail-first"):
        _warn_about_the_body(aux, on_rail)
