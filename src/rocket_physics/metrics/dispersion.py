"""`metrics/dispersion.py` -- what a set of Monte Carlo values says: statistics, the landing
scatter ellipse, and the share of samples below a limit. Missing values are NaN and left out.

Implements: eq:montecarlo:std-error
Implements: eq:montecarlo:ellipse
Docs: dev/docs/latex/analysis/montecarlo.tex.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.types.monte_carlo import LandingScatter, Statistics

#: The ellipse needs a covariance; three points is the least that is not a line.
MIN_LANDINGS_FOR_ELLIPSE = 3

#: The axes closer than this (relative) make the ellipse a circle.
ROUND_ELLIPSE = 1e-9


def statistics(values: np.ndarray) -> Statistics:
    """Mean, sample standard deviation, standard error of the mean, extremes and the 5th, 50th
    and 95th percentiles of the finite `values`."""
    found = values[np.isfinite(values)]
    if found.size == 0:
        return Statistics(0, *([np.nan] * 8))
    std = float(np.std(found, ddof=1)) if found.size > 1 else np.nan
    p5, median, p95 = np.percentile(found, [5, 50, 95])
    return Statistics(
        count=int(found.size),
        mean=float(np.mean(found)),
        std=std,
        std_error=std / np.sqrt(found.size),
        minimum=float(np.min(found)),
        p5=float(p5),
        median=float(median),
        p95=float(p95),
        maximum=float(np.max(found)),
    )


def landing_scatter(north: np.ndarray, east: np.ndarray) -> LandingScatter | None:
    """The 1-sigma ellipse of the landing points (see `LandingScatter` for the convention);
    `None` with fewer than `MIN_LANDINGS_FOR_ELLIPSE` landings."""
    landed = np.isfinite(north) & np.isfinite(east)
    if np.count_nonzero(landed) < MIN_LANDINGS_FOR_ELLIPSE:
        return None
    points = np.column_stack([north[landed], east[landed]])
    variances, axes = np.linalg.eigh(np.cov(points, rowvar=False))  # ascending
    major = axes[:, 1]  # (North, East) components of the long axis
    semi_major = float(np.sqrt(variances[1]))
    semi_minor = float(np.sqrt(max(variances[0], 0.0)))
    # A circle (or a single point) has no long axis: its bearing means nothing.
    is_round = semi_major - semi_minor <= ROUND_ELLIPSE * semi_major
    return LandingScatter(
        count=points.shape[0],
        mean_north=float(points[:, 0].mean()),
        mean_east=float(points[:, 1].mean()),
        semi_major=semi_major,
        semi_minor=semi_minor,
        bearing=np.nan if is_round else float(np.degrees(np.arctan2(major[1], major[0])) % 180.0),
    )


def fraction_below(values: np.ndarray, limit: float) -> tuple[float, float, int]:
    """The share of the finite `values` at or below `limit`, its standard error
    `sqrt(p (1 - p) / n)`, and `n`."""
    found = values[np.isfinite(values)]
    if found.size == 0:
        return np.nan, np.nan, 0
    p = float(np.mean(found <= limit))
    return p, float(np.sqrt(p * (1.0 - p) / found.size)), int(found.size)
