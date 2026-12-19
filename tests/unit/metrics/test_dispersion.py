"""metrics/dispersion.py: statistics of a Monte Carlo study and the landing scatter ellipse."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.metrics.dispersion import fraction_below, landing_scatter, statistics


def test_statistics_ignore_missing_values_and_report_the_standard_error() -> None:
    values = np.array([1.0, 2.0, 3.0, 4.0, np.nan])
    s = statistics(values)
    assert s.count == 4
    assert s.mean == pytest.approx(2.5)
    assert s.std == pytest.approx(np.std([1, 2, 3, 4], ddof=1))
    assert s.std_error == pytest.approx(s.std / 2.0)
    assert (s.minimum, s.median, s.maximum) == (1.0, 2.5, 4.0)


def test_statistics_of_nothing_are_nan_with_a_zero_count() -> None:
    s = statistics(np.array([np.nan, np.nan]))
    assert s.count == 0
    assert np.isnan(s.mean)


def test_the_ellipse_of_an_elongated_scatter_has_its_axes_and_bearing() -> None:
    rng = np.random.default_rng(3)
    along = rng.normal(0.0, 300.0, 20000)  # long axis
    across = rng.normal(0.0, 100.0, 20000)
    bearing = np.radians(60.0)  # clockwise from North towards East
    north = 50.0 + along * np.cos(bearing) - across * np.sin(bearing)
    east = -20.0 + along * np.sin(bearing) + across * np.cos(bearing)

    scatter = landing_scatter(north, east)

    assert scatter is not None
    assert scatter.count == 20000
    assert (scatter.mean_north, scatter.mean_east) == pytest.approx((50.0, -20.0), abs=6.0)
    assert scatter.semi_major == pytest.approx(300.0, rel=0.03)
    assert scatter.semi_minor == pytest.approx(100.0, rel=0.03)
    assert scatter.bearing == pytest.approx(60.0, abs=1.0)


def test_the_bearing_is_the_same_for_an_axis_pointing_the_other_way() -> None:
    north, east = np.array([-1.0, 0.0, 1.0]), np.array([-1.0, 0.0, 1.0])  # along 45 degrees
    assert landing_scatter(north, east).bearing == pytest.approx(45.0)  # type: ignore[union-attr]
    assert landing_scatter(-north, -east).bearing == pytest.approx(45.0)  # type: ignore[union-attr]


def test_too_few_landings_give_no_ellipse() -> None:
    assert landing_scatter(np.array([1.0, 2.0]), np.array([0.0, 1.0])) is None
    assert landing_scatter(np.array([np.nan] * 5), np.array([np.nan] * 5)) is None


def test_a_fraction_comes_with_its_standard_error() -> None:
    values = np.array([1.0] * 30 + [5.0] * 70 + [np.nan])
    p, std_error, n = fraction_below(values, 2.0)
    assert (p, n) == (0.3, 100)
    assert std_error == pytest.approx(np.sqrt(0.3 * 0.7 / 100))
