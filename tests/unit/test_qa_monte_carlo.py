"""QA checks of the Monte Carlo statistics, distributions and console text, against independent
numpy calculations. The strict xfail tests are open defects (see dev/docs/qa-report-monte-carlo.md):
they turn into failures when the defect is fixed, so the marker must then be removed."""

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
from rocket_physics.presentation import MonteCarloInfo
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


@pytest.mark.xfail(strict=True, reason="QA defect: a one-sample study emits a numpy RuntimeWarning")
def test_one_sample_inputs_table_emits_no_warning() -> None:
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        MonteCarloInfo(_result(None)).data_inputs()


@pytest.mark.xfail(strict=True, reason="QA defect: a rounded negative zero prints as -0.0")
def test_no_negative_zero_in_the_console_text() -> None:
    assert _text(-0.04, ".1f") == "0.0"
