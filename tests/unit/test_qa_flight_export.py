"""QA checks of the export: numbers recomputed here, not through the code's own helpers."""

from __future__ import annotations

import csv
import math
import tomllib
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

import rocket_physics.api as api
from rocket_physics.metrics.dispersion import landing_scatter, statistics
from rocket_physics.presentation import (
    csv_export,
    metric_sensitivity,
    plot_landing_scatter,
    plot_monte_carlo_dashboard,
    plot_position_dashboard,
    save_figure,
    write_flight_csv,
    write_study_csv,
)
from rocket_physics.types.monte_carlo import FailedSample, MonteCarloResult

DEMO = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"


def _config() -> dict:
    config = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    config["environment"]["atmosphere"] = {"name": "isa", "params": {}}
    config["site"].update(elevation=1400.0, rail_azimuth=30.0, rail_elevation=80.0)
    return config


def _rows(path: Path) -> list[list[str]]:
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.reader(stream))


def test_csv_values_match_an_isa_computed_here(tmp_path: Path) -> None:
    write_flight_csv(api.run_simulation("flight", _config()), tmp_path / "f.csv")
    header, *rows = _rows(tmp_path / "f.csv")
    c = {name: np.array([float(r[i]) for r in rows]) for i, name in enumerate(header)}

    height = -c["x_D [m]"]
    msl = 1400.0 + height
    np.testing.assert_allclose(c["altitude_agl [m]"], height, atol=1e-9)
    np.testing.assert_allclose(c["altitude_msl [m]"], msl, atol=1e-9)

    temperature = 288.15 - 0.0065 * msl
    pressure = 101325.0 * (temperature / 288.15) ** (9.80665 / (287.05287 * 0.0065))
    density = pressure / (287.05287 * temperature)
    speed = np.sqrt(c["v_N [m/s]"] ** 2 + c["v_E [m/s]"] ** 2 + c["v_D [m/s]"] ** 2)
    q = 0.5 * density * speed**2
    # 1e-4 covers geometric against geopotential altitude
    np.testing.assert_allclose(c["mach [-]"], speed / np.sqrt(1.4 * 287.05287 * temperature), 1e-4)
    np.testing.assert_allclose(c["dynamic_pressure [Pa]"], q, 1e-4)
    np.testing.assert_allclose(c["body_drag [N]"], q * 0.02 * 0.3, 1e-4)  # q S Cd

    assert math.degrees(c["axis_elevation [rad]"][0]) == pytest.approx(80.0)
    assert math.degrees(c["axis_azimuth [rad]"][0]) == pytest.approx(30.0)
    assert math.degrees(math.atan2(c["x_E [m]"][-1], c["x_N [m]"][-1])) == pytest.approx(30.0)


def _study(north: np.ndarray, east: np.ndarray, **kwargs: object) -> MonteCarloResult:
    n = len(north)
    names = ("apogee_agl", "apogee_time", "max_speed", "max_mach", "rail_exit_speed",
             "landing_range", "flight_time", "landing_speed")  # fmt: skip
    metrics = {name: np.ones(n) for name in names}
    metrics["landing_north"], metrics["landing_east"] = north, east
    summary = {"landing_range": statistics(metrics["landing_range"])}
    study = MonteCarloResult(n, 1, {}, {}, metrics, (), summary, landing_scatter(north, east))
    return replace(study, **kwargs)


@pytest.mark.parametrize("bearing", [0.0, 30.0, 135.0])
def test_the_95_percent_ellipse_has_the_chi_square_radius(bearing: float) -> None:
    pytest.importorskip("matplotlib")
    rng = np.random.default_rng(3)
    u, v = rng.normal(0.0, 40.0, 500), rng.normal(0.0, 10.0, 500)
    b = math.radians(bearing)
    north, east = u * math.cos(b) - v * math.sin(b), u * math.sin(b) + v * math.cos(b)
    ax = plot_landing_scatter(_study(north, east)).axes[0]
    outer = max(ax.patches, key=lambda p: p.width)
    path = outer.get_patch_transform().transform(outer.get_path().vertices)[:-1:3]
    d = path - [east.mean(), north.mean()]
    inverse = np.linalg.inv(np.cov(np.column_stack([east, north]), rowvar=False))
    np.testing.assert_allclose(np.einsum("ij,jk,ik->i", d, inverse, d), -2 * math.log(0.05), 1e-9)


def test_sensitivity_matches_the_normal_equations_with_correlated_inputs() -> None:
    rng = np.random.default_rng(5)
    a = rng.normal(8.0, 0.2, 200)
    b = 3.0 * a + rng.normal(0.0, 0.3, 200)
    y = 50.0 * a - 7.0 * b + rng.normal(0.0, 2.0, 200)
    study = MonteCarloResult(200, 1, {}, {"a": a, "b": b}, {"apogee_agl": y}, (), {}, None)
    got = metric_sensitivity(study)

    design = np.column_stack([np.ones(200), a, b])
    beta = np.linalg.solve(design.T @ design, design.T @ y)
    effect = beta[1:] * np.array([a.std(ddof=1), b.std(ddof=1)])
    residual = np.var(y - design @ beta, ddof=3)  # N - p - 1, p = 2
    total = residual + np.sum(effect**2)
    order = [("a", "b").index(name) for name in got.inputs]
    np.testing.assert_allclose(got.effect, effect[order], 1e-8)
    np.testing.assert_allclose(got.share, 100 * effect[order] ** 2 / total, 1e-8)
    assert got.lae == pytest.approx(100 * residual / total)


def test_a_reason_with_commas_quotes_and_line_breaks_stays_one_field(tmp_path: Path) -> None:
    reason = 'Error: a, b\nsecond "line" é'
    study = _study(np.ones(3), np.ones(3), failed=(FailedSample(1, reason),))
    path = tmp_path / "a folder é" / "study.csv"
    path.parent.mkdir()
    write_study_csv(study, path)
    header, *rows = _rows(path)
    assert len(rows) == 3 and {len(r) for r in rows} == {len(header)}
    assert rows[1][-2:] == ["failed", reason]


@pytest.mark.parametrize("duration", [0.01, 1.5, 8.0])  # on the rail, before apogee, not landed
def test_an_unfinished_flight_is_still_drawn(duration: float, tmp_path: Path) -> None:
    pytest.importorskip("matplotlib")
    config = _config()
    config["integration"]["duration"] = duration
    result = api.run_simulation("flight", config)
    assert save_figure(plot_position_dashboard(result), tmp_path / "p.png", dpi=40).exists()


def test_an_interrupted_re_fly_leaves_only_what_was_there(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    config = _config()
    config["dispersion"] = {"fields": {"rocket.dry_mass": {"normal": [5.0, 0.2]}}}
    study = api.run_monte_carlo(config, samples=2)
    (tmp_path / "other.txt").write_text("keep")
    calls: list[Path] = []

    def interrupted(flight: object, path: Path) -> None:
        calls.append(path)
        path.write_text("partial")
        if len(calls) == 2:
            raise KeyboardInterrupt

    monkeypatch.setattr(csv_export, "write_flight_csv", interrupted)
    with pytest.raises(KeyboardInterrupt):
        csv_export.write_sample_csvs(config, study, tmp_path)
    assert [p.name for p in tmp_path.iterdir()] == ["other.txt"]


def test_a_study_of_one_sample_is_drawn(tmp_path: Path) -> None:
    pytest.importorskip("matplotlib")
    figure = plot_monte_carlo_dashboard(_study(np.ones(1), np.ones(1)))
    assert save_figure(figure, tmp_path / "mc.png", dpi=40).exists()
