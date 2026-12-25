"""Monte Carlo: reproducible per-sample streams, failures kept and counted, the worker pool."""

from __future__ import annotations

import copy
import tomllib
from pathlib import Path

import numpy as np
import pytest

import rocket_physics.api as api
from rocket_physics.errors import ConfigError

DEMO = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"

DISPERSION = {
    "fields": {
        "rocket.dry_mass": {"normal": [5.0, 0.2]},
        "motor.thrust_curve.F": {"scale_normal": [0.03]},
        "site.rail_elevation": {"uniform": [82.0, 88.0]},
    }
}


def _scenario(dispersion: dict | None = None) -> dict:
    config = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    config["integration"]["max_step"] = 0.05  # coarse: these tests are about the study
    config["dispersion"] = copy.deepcopy(DISPERSION if dispersion is None else dispersion)
    return config


def test_a_study_is_reproducible_and_a_sample_does_not_depend_on_the_sample_count() -> None:
    few = api.run_monte_carlo(_scenario(), samples=3)
    more = api.run_monte_carlo(_scenario(), samples=5)
    again = api.run_monte_carlo(_scenario(), samples=3)

    for path in DISPERSION["fields"]:
        np.testing.assert_array_equal(few.inputs[path], again.inputs[path])
        np.testing.assert_array_equal(few.inputs[path], more.inputs[path][:3])
    np.testing.assert_array_equal(few.metrics["apogee_agl"], more.metrics["apogee_agl"][:3])


def test_every_sample_has_its_own_seed_and_the_draws_do_not_depend_on_it() -> None:
    seeds = [api.monte_carlo_sample(_scenario(), k).seed for k in range(5)]
    assert len(set(seeds)) == 5
    assert seeds == [api.monte_carlo_sample(_scenario(), k).seed for k in range(5)]
    first = api.monte_carlo_sample(_scenario(), 0)
    study = api.run_monte_carlo(_scenario(), samples=1)
    assert first.rocket.dry_mass == study.inputs["rocket.dry_mass"][0]


def test_the_pool_gives_the_same_study_as_one_process() -> None:
    serial = api.run_monte_carlo(_scenario(), samples=4, workers=1)
    pooled = api.run_monte_carlo(_scenario(), samples=4, workers=2)

    for name, values in serial.metrics.items():
        np.testing.assert_array_equal(pooled.metrics[name], values)
    assert pooled.failed == serial.failed


def test_a_sample_is_the_flight_of_its_own_scenario() -> None:
    study = api.run_monte_carlo(_scenario(), samples=3)
    flown = api.run_simulation("flight", api.monte_carlo_sample(_scenario(), 2))
    assert flown.apogee_agl[0] == study.metrics["apogee_agl"][2]
    assert flown.landings[0].ground_range == study.metrics["landing_range"][2]  # type: ignore[union-attr]
    (event,) = [e for e in flown.events.events if e.kind == "apogee"]
    assert study.metrics["apogee_time"][2] == event.time
    assert study.statistics["apogee_time"].count == 3


def test_a_flight_that_ends_before_apogee_has_no_apogee_time() -> None:
    config = _scenario()
    config["integration"]["duration"] = 2.0
    study = api.run_monte_carlo(config, samples=2)
    assert not study.failed
    assert np.isnan(study.metrics["apogee_time"]).all()
    assert study.statistics["apogee_time"].count == 0
    assert np.isfinite(study.metrics["apogee_agl"]).all()


def test_the_study_reports_statistics_and_the_landing_ellipse() -> None:
    study = api.run_monte_carlo(_scenario(), samples=6)

    apogee = study.statistics["apogee_agl"]
    assert apogee.count == 6
    assert apogee.mean == pytest.approx(np.mean(study.metrics["apogee_agl"]))
    assert apogee.std_error == pytest.approx(apogee.std / np.sqrt(6))
    assert study.landing is not None
    # No wind and a rail pointing East: every landing is on the East axis, a line, not a blob.
    assert study.landing.semi_major > 1.0
    assert study.landing.semi_minor == pytest.approx(0.0, abs=1e-6)
    assert study.landing.bearing == pytest.approx(90.0)
    assert np.isnan(study.metrics["max_mach"]).all()  # the demo atmosphere has no speed of sound


def test_a_failed_sample_is_listed_with_its_reason_and_still_counted() -> None:
    # A dry mass of 5 +- 5 kg is not positive for a good share of the draws.
    config = _scenario({"fields": {"rocket.dry_mass": {"normal": [5.0, 5.0]}}})
    study = api.run_monte_carlo(config, samples=12)

    assert study.samples == 12
    assert 0 < len(study.failed) < 12
    failed = study.failed[0]
    assert "dry_mass" in failed.reason
    assert np.isnan(study.metrics["apogee_agl"][failed.index])
    assert study.succeeded == 12 - len(study.failed)
    assert study.statistics["apogee_agl"].count == study.succeeded


def test_a_bad_path_is_refused_before_any_flight() -> None:
    config = _scenario({"fields": {"rocket.dry_mas": {"normal": [5.0, 0.2]}}})
    with pytest.raises(ConfigError, match="dry_mas"):
        api.run_monte_carlo(config, samples=1000)  # would take minutes if it started


def test_a_scenario_without_dispersion_is_refused() -> None:
    with pytest.raises(ConfigError, match="no dispersion"):
        api.run_monte_carlo(_scenario({"fields": {}}), samples=2)


def test_a_model_registered_at_run_time_needs_one_process(monkeypatch) -> None:
    import pydantic

    class Config(pydantic.BaseModel):
        pass

    # A fresh registry for this test, so "wind.mine" does not stay in the global one.
    monkeypatch.setattr(api, "_model_registry", None)

    api.register_model("wind", "mine", lambda config: None, config_model=Config)
    with pytest.raises(ConfigError, match="wind.mine.*workers=1"):
        api.run_monte_carlo(_scenario(), samples=2, workers=2)


def test_progress_is_reported_once_per_sample() -> None:
    class Sink:
        def __init__(self) -> None:
            self.fractions: list[float] = []

        def on_step(self, frac: float, message: str) -> None:
            self.fractions.append(frac)

    sink = Sink()
    api.run_monte_carlo(_scenario(), samples=3, progress=sink)
    assert sink.fractions == pytest.approx([1 / 3, 2 / 3, 1.0])
