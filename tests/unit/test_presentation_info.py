"""FlightInfo and MonteCarloInfo: printed text and the same numbers as data."""

from __future__ import annotations

import io
import tomllib
from contextlib import redirect_stdout
from pathlib import Path

import pytest

import rocket_physics.api as api
from rocket_physics.errors import ConfigError
from rocket_physics.presentation import FlightInfo, MonteCarloInfo

DEMO = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"


def _config() -> dict:
    config = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    config["integration"]["max_step"] = 0.05
    config["environment"]["atmosphere"] = {"name": "isa", "params": {}}
    config["recovery"] = {"parachutes": [{"drag_coefficient": 1.5, "area": 0.5, "delay": 1.0}]}
    config["dispersion"] = {
        "fields": {
            "rocket.dry_mass": {"normal": [5.0, 5.0]},
            "motor.thrust_curve.F": {"scale_normal": [0.03]},
        }
    }
    return config


def _printed(call) -> str:
    out = io.StringIO()
    with redirect_stdout(out):
        call()
    return out.getvalue()


@pytest.fixture(scope="module")
def flight() -> FlightInfo:
    return FlightInfo(api.run_simulation("flight", _config()))


def test_everything_prints_on_a_cp1252_console(flight: FlightInfo) -> None:
    text = _printed(flight.info_all)
    text.encode("cp1252")  # raises on a character the console cannot show
    text.encode("ascii")
    for title in ("Flight summary", "Aerodynamics along the flight", "Landing", "Motor"):
        assert title in text


def test_a_section_prints_its_rows_with_units_and_the_data_has_the_same_numbers(
    flight: FlightInfo,
) -> None:
    text = _printed(flight.info_summary)
    data = flight.data_summary()
    assert f"{data['apogee_agl']:.1f} m" in text
    assert f"{data['max_mach']:.2f} -" in text


def test_a_value_that_does_not_exist_prints_as_not_available() -> None:
    config = tomllib.loads(DEMO.read_text(encoding="utf-8"))  # constant density: no Mach number
    flight = FlightInfo(api.run_simulation("flight", config))
    assert flight.data_summary()["max_mach"] is None
    assert "n/a" in _printed(flight.info_summary)


def test_the_aero_table_has_a_line_for_every_event_and_the_peaks(flight: FlightInfo) -> None:
    table = flight.data_aero()["table"]
    labels = [line["label"] for line in table]
    assert {"rail exit", "burnout", "apogee", "parachute 1 open", "ground impact"} <= set(labels)
    assert [line["time"] for line in table] == sorted(line["time"] for line in table)
    opened = next(line for line in table if line["label"] == "parachute 1 open")
    assert opened["chute_drag"] > 0.0


def test_a_result_without_a_scenario_is_refused() -> None:
    result = api.run_simulation("flight", _config())
    from dataclasses import replace

    with pytest.raises(ConfigError, match="no scenario"):
        FlightInfo(replace(result, config_echo={}))


def test_the_study_prints_and_labels_a_value_or_a_factor() -> None:
    info = MonteCarloInfo(api.run_monte_carlo(_config(), samples=10))
    text = _printed(info.info_all)
    text.encode("cp1252")
    assert "normal[5.0, 5.0]  (value)" in text
    assert "scale_normal[0.03]  (factor)" in text
    assert "Failed samples" in text
    data = info.data_summary()
    assert data["samples"] == 10
    assert data["succeeded"] + data["failed"] == 10
    assert info.data_failures()["table"][0]["reason"]
