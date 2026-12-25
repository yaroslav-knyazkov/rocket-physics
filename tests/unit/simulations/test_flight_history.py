"""flight_history: Mach, dynamic pressure, drag, canopy drag and acceleration along a flight, worked
out from the same models the flight used."""

from __future__ import annotations

import tomllib
from pathlib import Path
from typing import Any

import numpy as np
import pytest

import rocket_physics.api as api
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig

DEMO = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"
G = 9.80665


def _scenario(**changes: Any) -> dict:
    config = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    config["site"]["rail_elevation"] = 90.0  # straight up, no wind: the flight is vertical
    config["site"]["rail_length"] = 3.0
    config["environment"]["atmosphere"] = {"name": "isa", "params": {}}
    config["rocket"]["aero"] = {
        "name": "tabulated",
        "params": {"mach": [0.0, 0.8, 1.2, 3.0], "cx": [0.4, 0.45, 0.7, 0.5]},
    }
    config["recovery"] = {"parachutes": [{"drag_coefficient": 1.5, "area": 0.6, "delay": 0.5}]}
    config.update(changes)
    return config


def test_the_history_matches_the_flight_samples_and_the_models() -> None:
    config = _scenario()
    result = api.run_simulation("flight", config)
    history = api.flight_history(config, result)

    assert history.t.shape == result.trajectory.t.shape
    assert history.height[-1] == pytest.approx(0.0, abs=1e-6)
    assert history.mass[0] == pytest.approx(5.5)
    assert history.mass[-1] == pytest.approx(5.0, abs=1e-3)  # the known burnout step error
    assert history.thrust[0] == pytest.approx(100.0)

    air = Isa(IsaConfig()).state(history.altitude)
    np.testing.assert_allclose(history.mach, history.air_speed / air.speed_of_sound)
    np.testing.assert_allclose(
        history.dynamic_pressure, 0.5 * air.density * history.air_speed**2, rtol=1e-12
    )
    np.testing.assert_allclose(
        history.drag, history.dynamic_pressure * 0.02 * history.drag_coefficient, rtol=1e-12
    )


@pytest.mark.parametrize("reference_pressure", [None, 101325.0])
def test_the_thrust_is_the_one_the_flight_used(reference_pressure: float | None) -> None:
    config = _scenario()
    config["site"]["elevation"] = 1400.0  # thin air, so the pressure correction is large
    if reference_pressure is not None:
        config["motor"]["reference_pressure"] = reference_pressure
    result = api.run_simulation("flight", config)
    history = api.flight_history(config, result)

    motor = config["motor"]
    burning = history.t < motor["burn_time"]
    assert burning.any() and not burning.all()
    expected = np.interp(history.t, motor["thrust_curve"]["t"], motor["thrust_curve"]["F"])
    if reference_pressure is not None:
        ambient = Isa(IsaConfig()).state(history.altitude).ambient_pressure
        correction = motor["nozzle_exit_area"] * (reference_pressure - ambient)
        assert correction[0] > 10.0
        expected = expected + np.where(burning, correction, 0.0)  # none after burnout
    np.testing.assert_allclose(history.thrust, expected, rtol=1e-12)


def test_a_coasting_rocket_decelerates_by_gravity_plus_its_own_drag() -> None:
    config = _scenario()
    config.pop("recovery")
    result = api.run_simulation("flight", config)
    history = api.flight_history(config, result)

    coasting = (history.t > 4.0) & (history.t < 0.9 * result.metrics["apogee_time"])
    expected = G + history.drag / history.mass
    np.testing.assert_allclose(history.acceleration[coasting], expected[coasting], rtol=2e-3)


def test_the_canopy_drag_is_zero_until_it_opens_and_then_carries_the_weight() -> None:
    config = _scenario()
    result = api.run_simulation("flight", config)
    history = api.flight_history(config, result)

    opened = next(e.time for e in result.events.events if e.kind == "parachute_open")
    assert np.all(history.chute_drag[history.t < opened - 1e-9] == 0.0)
    assert history.chute_drag.max() > 0.0
    # Just before touch-down the descent is steady: canopy plus body drag balance the weight.
    steady = (history.t > result.landings[0].time - 2.0) & (history.height > 5.0)
    total_drag = history.drag + history.chute_drag
    np.testing.assert_allclose(total_drag[steady], history.mass[steady] * G, rtol=0.03)


def test_mach_is_not_a_number_without_a_speed_of_sound() -> None:
    config = tomllib.loads(DEMO.read_text(encoding="utf-8"))  # constant-density atmosphere
    result = api.run_simulation("flight", config)
    history = api.flight_history(config, result)
    assert np.isnan(history.mach).all()
    assert np.isfinite(history.drag).all()
