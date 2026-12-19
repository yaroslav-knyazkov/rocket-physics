"""examples/demo_flight.py runs, prints, and its made-up rocket flies plausibly."""

from __future__ import annotations

import importlib.util
import io
import tomllib
from contextlib import redirect_stdout
from pathlib import Path

import rocket_physics.api as api

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"


def _load_demo():
    spec = importlib.util.spec_from_file_location("demo_flight", EXAMPLES / "demo_flight.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_demo_prints_a_flight_and_a_study() -> None:
    out = io.StringIO()
    with redirect_stdout(out):
        _load_demo().main(samples=4, workers=2)
    text = out.getvalue()
    text.encode("cp1252")
    for title in ("Flight summary", "Aerodynamics along the flight", "Monte Carlo summary"):
        assert title in text
    assert "Failed" in text


def test_the_demo_rocket_flies_a_plausible_flight() -> None:
    scenario = tomllib.loads((EXAMPLES / "demo_rocket.toml").read_text(encoding="utf-8"))
    result = api.run_simulation("flight", scenario)
    landing = result.landings[0]
    assert landing is not None
    assert 1500.0 < result.apogee_agl[0] < 2500.0  # about 2.6 kN s into 9 kg
    assert 20.0 < result.metrics["rail_exit_speed"] < 35.0  # fast enough to fly straight
    assert 4.0 < landing.speed < 8.0  # under the main
    assert 100.0 < landing.ground_range < 1500.0  # drifted downwind, not far
    # The point mass flies into the relative wind, so the climb arcs over towards the rail's
    # direction (West); the wind, from the West, then carries it back East on the way down.
    east = result.trajectory.position_site[0, :, 1]
    apogee = int(result.trajectory.altitude[0].argmax())
    assert landing.east > east[apogee]
