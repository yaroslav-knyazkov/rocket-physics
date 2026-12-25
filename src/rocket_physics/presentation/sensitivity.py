"""Which dispersed inputs of a Monte Carlo study drive a metric, by a linear fit.

    apogee = metric_sensitivity(study)                  # of the apogee above the pad
    speed = metric_sensitivity(study, "max_speed")

Plain numpy, no drawing; `plot_sensitivity` draws it."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from rocket_physics.errors import ConfigError
from rocket_physics.types.monte_carlo import MonteCarloResult

# A spread this small against the size of the values is rounding, not variation.
_CONSTANT_RTOL = 1e-12


@dataclass(frozen=True)
class Sensitivity:
    """The inputs in order of influence, the largest first; `share` and `effect` follow it.

    `share` is the percentage of the variance of the metric that an input explains, `effect` the
    signed change of the metric, in its own units, for +1 sample standard deviation of the input,
    and `lae` (linear approximation error) the percentage the linear fit does not explain.
    `share.sum() + lae` is 100. `samples` is the number of flights fitted."""

    metric: str
    inputs: tuple[str, ...]
    share: np.ndarray
    effect: np.ndarray
    lae: float
    samples: int


def metric_sensitivity(study: MonteCarloResult, metric: str = "apogee_agl") -> Sensitivity:
    """Ordinary least squares of `metric` on the dispersed inputs, as in RocketPy's
    `SensitivityModel`: with coefficients `beta_j`, input deviations `sigma_j` and residual
    deviation `sigma_eps`,

        share_j = 100 sigma_j^2 beta_j^2 / (sigma_eps^2 + sum_k sigma_k^2 beta_k^2)

    and `lae` is the same with `sigma_eps^2` on top. The deviations of the inputs are sample ones
    (N - 1); that of the residuals has `N - p - 1` degrees of freedom, `p` being the inputs that
    vary.

    This assumes that the metric responds nearly linearly to the inputs and that the inputs are
    independent (they are drawn independently). A large `lae` says the first does not hold, and
    the shares then mean little. With few samples the fit follows the noise: `lae` is uncertain and
    inputs without influence get a share.

    Failed samples and samples without a finite value are left out; an input that did not vary
    has no influence. `ConfigError` for an unknown metric, a study without inputs, a metric that
    does not vary, or too few samples (two more than the varying inputs are needed)."""
    if metric not in study.metrics:
        raise ConfigError(f"the study has no metric {metric!r}; it has {', '.join(study.metrics)}")
    if not study.inputs:
        raise ConfigError("the study has no dispersed inputs to attribute anything to")
    names = tuple(study.inputs)
    x = np.column_stack([study.inputs[name] for name in names]).astype(float)
    y = np.asarray(study.metrics[metric], dtype=float)
    usable = np.isfinite(y) & np.isfinite(x).all(axis=1)
    usable[[item.index for item in study.failed]] = False
    x, y = x[usable], y[usable]

    # one flight says nothing about what varies: count every input then
    varies = _varies(x) if len(y) > 1 else np.ones(len(names), dtype=bool)
    needed = int(varies.sum()) + 2  # the intercept, and one to tell the error from the fit
    if len(y) < needed:
        raise ConfigError(
            f"the sensitivity of {metric} to {int(varies.sum())} inputs needs at least {needed} "
            f"flights with a value, the study has {len(y)}"
        )
    if not _varies(y[:, np.newaxis])[0]:
        raise ConfigError(f"{metric} does not vary in this study: there is nothing to attribute")

    # On standardized inputs the fit is well conditioned whatever their units, and each
    # coefficient is beta_j sigma_j, the effect of one standard deviation.
    z = (x[:, varies] - x[:, varies].mean(axis=0)) / x[:, varies].std(axis=0, ddof=1)
    design = np.column_stack([np.ones(len(y)), z])
    coefficients = np.linalg.lstsq(design, y, rcond=None)[0]
    effect = np.zeros(len(names))
    effect[varies] = coefficients[1:]

    residual = y - design @ coefficients  # zero mean: the fit has an intercept
    error_variance = np.sum(residual**2) / (len(y) - design.shape[1])
    total = error_variance + np.sum(effect**2)
    order = np.argsort(-np.abs(effect), kind="stable")
    return Sensitivity(
        metric=metric,
        inputs=tuple(names[i] for i in order),
        share=100.0 * effect[order] ** 2 / total,
        effect=effect[order],
        lae=float(100.0 * error_variance / total),
        samples=len(y),
    )


def _varies(values: np.ndarray) -> np.ndarray:
    """Per column of `values` `(samples, columns)`, whether it is more than rounding."""
    return np.ptp(values, axis=0) > _CONSTANT_RTOL * np.abs(values).max(axis=0)
