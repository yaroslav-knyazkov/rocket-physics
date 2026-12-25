"""The result of a Monte Carlo study: what was drawn, what each flight gave, and the summary."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Statistics:
    """Summary of the finite values of one metric. `std_error` is the standard error of the
    mean, `std / sqrt(count)`: how far `mean` itself is uncertain because of the number of
    samples. `count` can be below the number of samples (a failed or a not-landed sample has
    no value). All fields but `count` are NaN when `count` is 0."""

    count: int
    mean: float
    std: float
    std_error: float
    minimum: float
    p5: float
    median: float
    p95: float
    maximum: float


@dataclass(frozen=True)
class LandingScatter:
    """Where the rocket lands, as the 1-sigma ellipse of the landing points (launch-site axes).

    `semi_major` and `semi_minor` (m) are the standard deviations along the principal axes of
    the sample covariance of (North, East); the ellipse holds about 39 % of a Gaussian scatter
    (1-sigma in two dimensions), 2.45 times the semi-axes hold 95 %. `bearing` (deg, in
    `[0, 180)`) is the direction of the major axis, clockwise from North towards East; NaN when
    the ellipse is a circle."""

    count: int
    mean_north: float
    mean_east: float
    semi_major: float
    semi_minor: float
    bearing: float


@dataclass(frozen=True)
class FailedSample:
    index: int
    reason: str


@dataclass(frozen=True)
class MonteCarloResult:
    """One entry per sample, in sample order, for `inputs` and `metrics`.

    `inputs[path]` is what was drawn for that dispersed field: its new value, or the factor
    on the nominal value for a `scale_normal` field. `metrics[name]` is NaN for a sample that
    failed, and for a landing metric of a sample that did not land. `failed` lists the failed
    samples with the reason; a failed sample still counts in `samples`."""

    samples: int
    seed: int
    distributions: dict[str, dict[str, list[float]]]
    inputs: dict[str, np.ndarray]
    metrics: dict[str, np.ndarray]
    failed: tuple[FailedSample, ...]
    statistics: dict[str, Statistics]
    landing: LandingScatter | None

    @property
    def succeeded(self) -> int:
        return self.samples - len(self.failed)

    @property
    def not_landed(self) -> int:
        """Samples that flew but have no landing (the flight ended before touch-down)."""
        return self.succeeded - self.statistics["landing_range"].count
