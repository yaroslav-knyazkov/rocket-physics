"""Dispersion: validated distributions, paths into the scenario, drawing and applying."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.config.dispersion import Dispersion
from rocket_physics.errors import ConfigError

NOMINAL = {
    "rocket": {"dry_mass": 5.0, "name": "x"},
    "motor": {"burn_time": 2.0, "thrust_curve": {"t": [0.0, 1.0], "F": [100.0, 50.0]}},
    "recovery": {"parachutes": [{"drag_coefficient": 1.5}, {"drag_coefficient": 2.2}]},
}


def _dispersion(**fields: dict) -> Dispersion:
    return Dispersion.model_validate(
        {"fields": {k.replace("__", "."): v for k, v in fields.items()}}
    )


@pytest.mark.parametrize(
    "spec",
    [
        {"normal": [1.0]},  # wrong parameter count
        {"normal": [1.0, -0.1]},  # negative sigma
        {"uniform": [2.0, 1.0]},  # low above high
        {"gamma": [1.0, 2.0]},  # unknown distribution
        {"normal": [1.0, 0.1], "uniform": [0.0, 1.0]},  # two at once
        {"normal": [1.0, float("nan")]},
    ],
)
def test_a_bad_distribution_is_refused_when_the_config_is_built(spec: dict) -> None:
    with pytest.raises(Exception, match="rocket.dry_mass"):
        Dispersion.model_validate({"fields": {"rocket.dry_mass": spec}})


@pytest.mark.parametrize(
    ("path", "spec", "message"),
    [
        ("rocket.dry_mas", {"normal": [5.0, 0.1]}, "no 'dry_mas' in rocket"),
        ("rocket.name", {"normal": [5.0, 0.1]}, "must be a number"),
        ("recovery.parachutes.5.drag_coefficient", {"normal": [1.0, 0.1]}, "no '5'"),
        ("motor.thrust_curve.F", {"normal": [1.0, 0.1]}, "is a list; use scale_normal"),
        ("motor.burn_time", {"normal": [2.0, 0.1]}, "tied to the thrust curve"),
        ("motor.thrust_curve.t", {"scale_normal": [0.1]}, "not allowed"),
    ],
)
def test_a_bad_path_is_refused_before_any_run(path: str, spec: dict, message: str) -> None:
    dispersion = Dispersion.model_validate({"fields": {path: spec}})
    with pytest.raises(ConfigError, match=message):
        dispersion.check(NOMINAL)


def test_a_draw_is_reproducible_and_lands_in_the_scenario() -> None:
    dispersion = _dispersion(
        rocket__dry_mass={"normal": [5.0, 0.1]},
        recovery__parachutes__1__drag_coefficient={"scale_normal": [0.1]},
    )
    dispersion.check(NOMINAL)
    first = dispersion.draw(np.random.default_rng(7))
    assert first == dispersion.draw(np.random.default_rng(7))

    varied = dispersion.apply(NOMINAL, first)
    assert varied["rocket"]["dry_mass"] == first["rocket.dry_mass"]
    assert varied["recovery"]["parachutes"][1]["drag_coefficient"] == pytest.approx(
        2.2 * first["recovery.parachutes.1.drag_coefficient"]
    )
    assert NOMINAL["rocket"]["dry_mass"] == 5.0  # the nominal scenario is not touched


def test_a_list_is_scaled_as_a_whole_by_one_factor() -> None:
    dispersion = _dispersion(motor__thrust_curve__F={"scale_normal": [0.03]})
    factor = 1.02
    varied = dispersion.apply(NOMINAL, {"motor.thrust_curve.F": factor})
    assert varied["motor"]["thrust_curve"]["F"] == pytest.approx([102.0, 51.0])


def test_the_draws_have_the_stated_mean_and_spread() -> None:
    dispersion = _dispersion(rocket__dry_mass={"normal": [5.0, 0.1]})
    rng = np.random.default_rng(1)
    values = np.array([dispersion.draw(rng)["rocket.dry_mass"] for _ in range(4000)])
    assert values.mean() == pytest.approx(5.0, abs=0.01)
    assert values.std() == pytest.approx(0.1, rel=0.05)
