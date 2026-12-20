"""QA checks of the Monte Carlo statistics, distributions and console text, against independent
numpy calculations, and the fixes of the defects in dev/docs/qa-report-monte-carlo.md."""

from __future__ import annotations

import copy
import tomllib
import warnings
from pathlib import Path

import numpy as np
import pytest

import rocket_physics.api as api
import rocket_physics.simulations.monte_carlo as mc
from rocket_physics.config.dispersion import Dispersion
from rocket_physics.errors import ConfigError
from rocket_physics.metrics.dispersion import landing_scatter, statistics
from rocket_physics.presentation import FlightInfo, MonteCarloInfo
from rocket_physics.presentation.render import _text
from rocket_physics.types.monte_carlo import LandingScatter, MonteCarloResult, Statistics

DEMO = Path(__file__).resolve().parents[2] / "examples" / "demo_rocket.toml"


def _demo() -> dict:
    return tomllib.loads(DEMO.read_text(encoding="utf-8"))


@pytest.mark.parametrize("n", [2, 3, 7, 50])
def test_statistics_match_numpy(n: int) -> None:
    v = np.random.default_rng(n).normal(10.0, 3.0, n)
    s = statistics(v)
    assert s.count == n
    assert s.mean == pytest.approx(v.mean(), rel=1e-12)
    assert s.std == pytest.approx(v.std(ddof=1), rel=1e-12)
    assert s.std_error == pytest.approx(v.std(ddof=1) / np.sqrt(n), rel=1e-12)
    assert (s.p5, s.median, s.p95) == pytest.approx(tuple(np.percentile(v, [5, 50, 95])))


def test_statistics_ignore_nan_and_inf_and_handle_one_and_none() -> None:
    s = statistics(np.array([np.nan, 1.0, 2.0, np.inf, 3.0]))
    assert (s.count, s.mean, s.std) == (3, 2.0, 1.0)
    one = statistics(np.array([4.0, np.nan]))
    assert one.count == 1 and one.mean == 4.0 and np.isnan(one.std) and np.isnan(one.std_error)
    none = statistics(np.full(3, np.nan))
    assert none.count == 0 and np.isnan(none.mean)


def test_ellipse_matches_closed_form_covariance() -> None:
    rng = np.random.default_rng(5)
    north = rng.normal(0, 50, 40)
    east = rng.normal(100, 20, 40) + 0.7 * north
    got = landing_scatter(north, east)
    assert got is not None
    c = np.cov(np.c_[north, east].T)
    half = np.sqrt(((c[0, 0] - c[1, 1]) / 2) ** 2 + c[0, 1] ** 2)
    assert got.semi_major == pytest.approx(np.sqrt((c[0, 0] + c[1, 1]) / 2 + half), rel=1e-10)
    assert got.semi_minor == pytest.approx(np.sqrt((c[0, 0] + c[1, 1]) / 2 - half), rel=1e-10)
    bearing = np.degrees(0.5 * np.arctan2(2 * c[0, 1], c[0, 0] - c[1, 1])) % 180.0
    assert got.bearing == pytest.approx(bearing, abs=1e-8)


@pytest.mark.parametrize(
    ("north", "east", "bearing"),
    [
        ([0, 100, -100], [0, 0, 0], 0.0),
        ([0, 0, 0], [0, 100, -100], 90.0),
        ([0, 100, -100], [0, 100, -100], 45.0),
        ([0, 100, -100], [0, -100, 100], 135.0),
    ],
)
def test_ellipse_bearing_is_clockwise_from_north(north, east, bearing) -> None:
    got = landing_scatter(np.array(north, float), np.array(east, float))
    assert got is not None and got.bearing == pytest.approx(bearing)


def test_ellipse_needs_three_landings_after_dropping_nan() -> None:
    assert landing_scatter(np.array([1.0, 2.0, np.nan]), np.array([1.0, 5.0, 2.0])) is None


def test_the_distributions_have_the_requested_moments() -> None:
    d = Dispersion(
        fields={
            "a": {"normal": [5.0, 0.3]},
            "b": {"uniform": [2.0, 6.0]},
            "c": {"scale_normal": [0.1]},
        }
    )
    rng = np.random.default_rng(0)
    draws = [d.draw(rng) for _ in range(200_000)]
    a, b, c = (np.array([x[k] for x in draws]) for k in "abc")
    assert (a.mean(), a.std(ddof=1)) == pytest.approx((5.0, 0.3), rel=5e-3)
    assert (b.mean(), b.std(ddof=1)) == pytest.approx((4.0, 4.0 / np.sqrt(12)), rel=5e-3)
    assert (c.mean(), c.std(ddof=1)) == pytest.approx((1.0, 0.1), rel=5e-3)
    assert 2.0 <= b.min() and b.max() <= 6.0


@pytest.mark.parametrize(
    "fields",
    [
        {"rocket.nope": {"normal": [1, 1]}},
        {"rocket.dry_mass.x": {"normal": [1, 1]}},
        {"motor.burn_time": {"normal": [3.2, 0.1]}},
        {"motor.thrust_curve.t": {"scale_normal": [0.1]}},
        {"rocket.reference_area": {"normal": [0.0078, 0.0001]}},
        {"rocket.geometry.nose.length": {"normal": [0.4, 0.01]}},
        {"seed": {"normal": [1, 1]}},
        {"motor.thrust_curve.F": {"normal": [1, 1]}},
        {"recovery.parachutes.5.area": {"normal": [1, 1]}},
        {"recovery.parachutes.0.open_at": {"normal": [1, 1]}},
        {"rocket.inertia_dry": {"normal": [1, 1]}},
        {"": {"normal": [1, 1]}},
    ],
)
def test_a_bad_path_is_refused_before_any_flight(fields, monkeypatch) -> None:
    def no_flight(*_a, **_k):
        raise AssertionError("a flight was started")

    monkeypatch.setattr(mc, "run_flight_from_scenario", no_flight)
    scenario = _demo()
    scenario["dispersion"] = {"fields": fields}
    with pytest.raises(ConfigError):
        api.run_monte_carlo(scenario, samples=3)


def test_the_study_does_not_modify_the_scenario_and_the_sample_is_a_new_dict() -> None:
    scenario = _demo()
    before = copy.deepcopy(scenario)
    one = api.monte_carlo_sample(scenario, 2)
    assert scenario == before
    assert one.seed != api.monte_carlo_sample(scenario, 3).seed
    assert one.rocket.dry_mass != scenario["rocket"]["dry_mass"]


def _result(landing: LandingScatter | None) -> MonteCarloResult:
    stat = Statistics(1, 1.0, np.nan, np.nan, 1.0, 1.0, 1.0, 1.0, 1.0)
    from rocket_physics.presentation.layout import MC_METRICS

    return MonteCarloResult(
        samples=2,
        seed=0,
        distributions={"site.rail_elevation": {"normal": [85.0, 1.0]}},
        inputs={"site.rail_elevation": np.array([85.0])},
        metrics={},
        failed=(),
        statistics={name: stat for name in MC_METRICS},
        landing=landing,
    )


def test_one_sample_inputs_table_emits_no_warning() -> None:
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        MonteCarloInfo(_result(None)).data_inputs()


def test_no_negative_zero_in_the_console_text() -> None:
    assert _text(-0.04, ".1f") == "0.0"
    assert _text(-1.5, ".1f") == "-1.5"
    assert _text(float("-inf"), ".1f") == "-inf"


def test_a_round_scatter_has_no_bearing() -> None:
    north = np.array([1.0, -1.0, 0.0, 0.0])
    east = np.array([0.0, 0.0, 1.0, -1.0])
    got = landing_scatter(north, east)
    assert got is not None and np.isnan(got.bearing)


def test_a_landing_on_the_pad_has_no_bearing() -> None:
    config = _demo()
    config["site"]["rail_elevation"] = 90.0
    config["environment"]["wind"] = {"name": "zero", "params": {}}
    info = FlightInfo(api.run_simulation("flight", config))
    assert info.data_landing()["bearing"] is None


def test_a_failed_sample_gives_a_short_one_line_reason() -> None:
    config = _demo()
    config["dispersion"] = {"fields": {"rocket.dry_mass": {"normal": [-1.0, 0.1]}}}
    config["integration"]["max_step"] = 0.5
    study = api.run_monte_carlo(config, samples=2)
    reasons = [f.reason for f in study.failed]
    assert reasons and all("\n" not in r and "http" not in r for r in reasons)
    assert all(len(r) <= mc.MAX_REASON_CHARS for r in reasons)
    assert "rocket.dry_mass" in reasons[0]


def test_samples_that_flew_but_did_not_land_are_counted_and_shown() -> None:
    result = _result(None)
    stats = dict(result.statistics)
    stats["landing_range"] = Statistics(0, *([np.nan] * 8))
    one_flown = MonteCarloResult(**{**vars(result), "statistics": stats})
    assert one_flown.not_landed == one_flown.succeeded == 2
    assert MonteCarloInfo(one_flown).data_summary()["not_landed"] == 2


def test_too_few_landings_say_so_and_keep_the_count() -> None:
    result = _result(None)  # statistics hold 1 landing, no ellipse
    data = MonteCarloInfo(result).data_landing()
    assert data["count"] == 1
    assert data["ellipse"] == "needs 3+"


def test_parachute_events_say_which_canopy_opened() -> None:
    config = _demo()
    config["integration"]["max_step"] = 0.2
    result = api.run_simulation("flight", config)
    opened = [e for e in result.events.events if e.kind == "parachute_open"]
    assert [e.canopy for e in opened] == [1, 2]
    labels = [line["label"] for line in FlightInfo(result).data_aero()["table"]]
    assert {"parachute 1 open", "parachute 2 open"} <= set(labels)


def test_max_acceleration_and_canopy_drag_do_not_depend_on_the_step() -> None:
    shown = []
    for step in (0.1, 0.05, 0.0125):
        config = _demo()
        config["integration"]["max_step"] = step
        info = FlightInfo(api.run_simulation("flight", config))
        shown.append(
            (info.data_summary()["max_acceleration"], info.data_aero()["chute_drag_landing"])
        )
    accelerations, drags = zip(*shown)
    assert max(accelerations) == pytest.approx(min(accelerations), rel=0.05)
    assert max(drags) == pytest.approx(min(drags), rel=0.05)
