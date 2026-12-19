"""Wind selected from a scenario (`environment.wind`) against an independent scipy integration of
the demo scenario's own rocket: constant wind, wind from a table of heights, and zero wind
identical to no wind. Axes are North, East, Down; the wind is given as the direction it blows FROM.
"""

from __future__ import annotations

import math
import tomllib
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from scipy.integrate import solve_ivp
from tolerances import POINT_LANDING_POSITION, POINT_LANDING_TIME

from rocket_physics.config.scenario import Scenario
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight_from_scenario

DEMO = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"
G = 9.80665
RHO = 1.225
CD = 0.3
S_REF = 0.02
DRY, PROP, BURN = 5.0, 0.5, 2.0
T_CURVE = [0.0, 0.5, 1.0, 1.5, 2.0]
F_CURVE = [100.0, 150.0, 150.0, 120.0, 0.0]
RAIL_LENGTH, RAIL_ELEVATION, RAIL_AZIMUTH = 3.0, 85.0, 90.0

# heights above the pad (m), speeds (m/s), directions the wind blows FROM (degrees from North)
TABLE = {
    "heights_m": [0.0, 60.0, 120.0],
    "speeds_m_s": [2.0, 6.0, 9.0],
    "directions_from_deg": [90.0, 120.0, 200.0],
}


def _data(wind: dict[str, Any] | None = None) -> dict[str, Any]:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    if wind is not None:
        data["environment"]["wind"] = wind
    return data


def _run(data: dict[str, Any], duration: float = 30.0) -> Any:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return run_flight_from_scenario(
        Scenario.validate(data),
        registry,
        flight_duration_s=duration,  # type: ignore[arg-type]
    )


def _constant(speed: float, from_deg: float) -> dict[str, Any]:
    return {"name": "uniform", "params": {"speed_m_s": speed, "direction_from_deg": from_deg}}


def _profile() -> dict[str, Any]:
    return {"name": "profile", "params": TABLE}


def _blow_to(speed: float, from_deg: float) -> np.ndarray:
    """North, East, Down velocity of the air, written out independently of the code."""
    to = math.radians(from_deg + 180.0)
    return np.array([speed * math.cos(to), speed * math.sin(to), 0.0])


def _table_wind(height: float) -> np.ndarray:
    parts = [_blow_to(s, d) for s, d in zip(TABLE["speeds_m_s"], TABLE["directions_from_deg"])]
    return np.array(
        [np.interp(height, TABLE["heights_m"], [p[i] for p in parts]) for i in range(3)]
    )


def _landing_by_scipy(wind) -> tuple[float, np.ndarray]:
    """Rail phase along the rail, then free flight with the axis along the relative velocity."""
    el, az = math.radians(RAIL_ELEVATION), math.radians(RAIL_AZIMUTH)
    e = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), -math.sin(el)])
    g = np.array([0.0, 0.0, G])

    def mass(t):
        return DRY + PROP * (1.0 - min(t / BURN, 1.0))

    def force(t, pos, vel, on_rail):
        v_rel = vel - wind(-pos[2])
        speed = np.linalg.norm(v_rel)
        axis = e if on_rail or speed < 1e-6 else v_rel / speed
        thrust = np.interp(t, T_CURVE, F_CURVE) * axis
        drag = -0.5 * RHO * CD * S_REF * speed * v_rel
        return thrust + drag + mass(t) * g

    def rail(t, u):
        return [u[1], e @ force(t, u[0] * e, u[1] * e, True) / mass(t)]

    hit = lambda t, u: u[0] - RAIL_LENGTH  # noqa: E731
    hit.terminal, hit.direction = True, 1
    r = solve_ivp(rail, (0, 10), [0, 0], events=hit, rtol=1e-12, atol=1e-12, method="DOP853")
    t0, (_, v0) = r.t_events[0][0], r.y_events[0][0]

    def free(t, y):
        return np.concatenate([y[3:], force(t, y[:3], y[3:], False) / mass(t)])

    ground = lambda t, y: y[2] if t > t0 + 1.0 else -1.0  # noqa: E731
    ground.terminal, ground.direction = True, 1
    f = solve_ivp(
        free,
        (t0, 60.0),
        np.concatenate([e * RAIL_LENGTH, e * v0]),
        events=ground,
        rtol=1e-12,
        atol=1e-12,
        method="DOP853",
    )
    return f.t_events[0][0], f.y_events[0][0][:3]


@pytest.mark.parametrize(
    ("wind", "reference"),
    [
        (_constant(5.0, 90.0), lambda h: _blow_to(5.0, 90.0)),
        (_constant(8.0, 250.0), lambda h: _blow_to(8.0, 250.0)),
        (_profile(), _table_wind),
    ],
    ids=["from-east", "from-west-south-west", "table"],
)
def test_the_landing_agrees_with_an_independent_integration(wind, reference) -> None:
    landing = _run(_data(wind)).landings[0]
    assert landing is not None
    t_land, pos = _landing_by_scipy(reference)
    assert landing.time == pytest.approx(t_land, abs=POINT_LANDING_TIME.atol)
    assert landing.north == pytest.approx(pos[0], abs=POINT_LANDING_POSITION.atol)
    assert landing.east == pytest.approx(pos[1], abs=POINT_LANDING_POSITION.atol)


def test_a_headwind_moves_the_landing_and_keeps_the_flight_in_the_plane() -> None:
    """The point mass flies nose into the relative wind, so thrust leans into a headwind (it
    lands further downrange here); the scipy tests above hold the exact numbers."""
    calm = _run(_data()).landings[0]
    windy = _run(_data(_constant(5.0, 90.0))).landings[0]
    assert calm is not None and windy is not None
    assert abs(windy.east - calm.east) > 1.0
    assert windy.north == pytest.approx(calm.north, abs=1e-6)


def test_zero_speed_wind_is_identical_to_no_wind() -> None:
    calm = _run(_data(), 20.0)
    for wind in (_constant(0.0, 123.0), {"name": "zero"}):
        other = _run(_data(wind), 20.0)
        np.testing.assert_array_equal(other.trajectory.y, calm.trajectory.y)
    table = {**TABLE, "speeds_m_s": [0.0, 0.0, 0.0]}
    np.testing.assert_array_equal(
        _run(_data({"name": "profile", "params": table}), 20.0).trajectory.y, calm.trajectory.y
    )


def test_the_result_records_the_wind_model_that_was_used() -> None:
    assert _run(_data(_profile()), 5.0).provenance.model_selection["wind"] == "profile"
