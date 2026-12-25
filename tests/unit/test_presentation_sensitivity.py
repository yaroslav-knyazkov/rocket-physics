"""Sensitivity of a Monte Carlo metric to the dispersed inputs, on synthetic linear studies."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.errors import ConfigError
from rocket_physics.presentation import metric_sensitivity as sensitivity
from rocket_physics.types.monte_carlo import FailedSample, MonteCarloResult


def _study(
    inputs: dict[str, np.ndarray], apogee: np.ndarray, failed: tuple[int, ...] = ()
) -> MonteCarloResult:
    bad = tuple(FailedSample(k, "boom") for k in failed)
    return MonteCarloResult(len(apogee), 1, {}, inputs, {"apogee_agl": apogee}, bad, {}, None)


def _linear(samples: int = 4000, noise: float = 3.0) -> MonteCarloResult:
    """apogee = 1000 + 50 mass - 2000 cd + 0 idle + noise; inputs of very different scale."""
    rng = np.random.default_rng(7)
    mass = rng.normal(8.0, 0.2, samples)
    cd = rng.normal(1.0, 0.01, samples)
    idle = rng.normal(1e6, 1e4, samples)
    apogee = 1000.0 + 50.0 * mass - 2000.0 * cd + rng.normal(0.0, noise, samples)
    return _study({"mass": mass, "cd": cd, "idle": idle}, apogee)


def _by_name(result, values: np.ndarray) -> dict[str, float]:
    return dict(zip(result.inputs, values, strict=True))


def test_it_recovers_the_coefficients_of_a_linear_study() -> None:
    study = _linear()
    got = sensitivity(study)
    assert got.metric == "apogee_agl"
    assert got.samples == 4000
    effect = _by_name(got, got.effect)
    sigma = {name: np.std(values, ddof=1) for name, values in study.inputs.items()}
    assert effect["mass"] == pytest.approx(50.0 * sigma["mass"], rel=0.03)
    assert effect["cd"] == pytest.approx(-2000.0 * sigma["cd"], rel=0.03)
    # sorted by size, the irrelevant input last and near zero
    assert got.inputs == ("cd", "mass", "idle")
    assert _by_name(got, got.share)["idle"] < 0.1
    # variances: cd 400, mass 100, noise 9
    assert _by_name(got, got.share)["cd"] == pytest.approx(100 * 400 / 509, rel=0.05)
    assert got.lae == pytest.approx(100 * 9 / 509, rel=0.15)


def test_the_shares_and_the_linear_approximation_error_add_up_to_100() -> None:
    got = sensitivity(_linear(samples=30, noise=10.0))
    assert got.share.sum() + got.lae == pytest.approx(100.0)


def test_another_metric_can_be_asked_for() -> None:
    study = _linear()
    study.metrics["flight_time"] = 2.0 * study.inputs["mass"]
    got = sensitivity(study, "flight_time")
    assert got.inputs[0] == "mass"
    assert got.lae == pytest.approx(0.0, abs=1e-8)


def test_an_input_that_did_not_vary_has_no_influence() -> None:
    study = _linear()
    study.inputs["fixed"] = np.full(4000, 0.1)
    got = sensitivity(study)
    assert _by_name(got, got.share)["fixed"] == 0.0
    assert _by_name(got, got.effect)["fixed"] == 0.0
    assert got.inputs[0] == "cd"


def test_failed_samples_and_non_finite_values_are_left_out() -> None:
    clean = _linear(samples=50)
    apogee = clean.metrics["apogee_agl"].copy()
    apogee[0] = 1e9  # a failed sample that still holds a number
    apogee[1], apogee[2] = np.nan, np.inf
    got = sensitivity(_study(clean.inputs, apogee, failed=(0,)))
    expected = sensitivity(
        _study({n: v[3:] for n, v in clean.inputs.items()}, clean.metrics["apogee_agl"][3:])
    )
    assert got.samples == 47
    np.testing.assert_allclose(got.effect, expected.effect)
    assert got.lae == pytest.approx(expected.lae)


def test_the_residual_variance_counts_the_fitted_coefficients() -> None:
    study = _linear(samples=6)  # 3 inputs and the intercept leave 2 degrees of freedom
    got = sensitivity(study)
    design = np.column_stack([np.ones(6), *study.inputs.values()])
    y = study.metrics["apogee_agl"]
    residual = y - design @ np.linalg.lstsq(design, y, rcond=None)[0]
    error = float(np.sum(residual**2)) / 2
    assert got.lae == pytest.approx(100.0 * error / (error + np.sum(got.effect**2)), rel=1e-6)


@pytest.mark.parametrize("samples", [0, 1, 4])
def test_too_few_samples_says_how_many_are_needed(samples: int) -> None:
    study = _linear(samples=samples)  # 3 inputs: one more than the 4 unknowns of the fit
    with pytest.raises(ConfigError, match="at least 5"):
        sensitivity(study)


def test_as_many_samples_as_needed_are_enough() -> None:
    assert sensitivity(_linear(samples=5)).samples == 5


@pytest.mark.parametrize(
    ("study", "message"),
    [
        (_study({}, np.arange(10.0)), "no dispersed inputs"),
        (_study({"a": np.arange(10.0)}, np.full(10, 3.3)), "does not vary"),
    ],
)
def test_nothing_to_attribute_is_refused(study: MonteCarloResult, message: str) -> None:
    with pytest.raises(ConfigError, match=message):
        sensitivity(study)


def test_an_unknown_metric_is_refused() -> None:
    with pytest.raises(ConfigError, match="wobble"):
        sensitivity(_linear(), "wobble")
