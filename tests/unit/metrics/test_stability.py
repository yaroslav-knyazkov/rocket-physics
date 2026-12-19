"""metrics/stability.py (RP-030, architecture §9.3): static margin in calibers, and its history
over the burn. Pure functions over arrays; the centre of pressure enters as a number."""

from __future__ import annotations

import numpy as np
import pytest
from tolerances import ANALYTIC

from rocket_physics.errors import ConfigError
from rocket_physics.metrics.stability import static_margin, static_margin_history
from rocket_physics.models.mass.centre_of_mass import CentreOfMass, CentreOfMassConfig


def _centre_of_mass() -> CentreOfMass:
    return CentreOfMass(
        CentreOfMassConfig(
            inert_mass_kg=4.0,
            inert_station_m=1.0,
            propellant_mass_kg=2.0,
            propellant_station_m=1.4,
            burn_time_s=3.0,
        )
    )


def test_static_margin_is_cp_minus_cm_over_the_caliber() -> None:
    # CP 0.2 m behind CM, 0.08 m caliber -> 2.5 calibers.
    margin = static_margin(np.array(1.2), np.array(1.0), 0.08)

    assert margin == pytest.approx(2.5, rel=ANALYTIC.rtol)


def test_static_margin_is_negative_when_the_cp_is_ahead_of_the_cm() -> None:
    assert static_margin(np.array(0.9), np.array(1.0), 0.1) < 0.0


def test_static_margin_works_elementwise_on_arrays() -> None:
    x_cp = np.array([1.2, 1.3, 1.4])
    x_cm = np.array([1.0, 1.0, 1.2])

    margin = static_margin(x_cp, x_cm, 0.1)

    np.testing.assert_allclose(margin, [2.0, 3.0, 2.0], rtol=ANALYTIC.rtol)


def test_static_margin_rejects_a_non_positive_caliber() -> None:
    with pytest.raises(ConfigError, match="reference_diameter"):
        static_margin(np.array(1.2), np.array(1.0), 0.0)


def test_scaling_every_length_leaves_the_margin_unchanged() -> None:
    x_cp = np.array([1.2, 1.35])
    x_cm = np.array([1.0, 1.1])
    k = 3.7

    base = static_margin(x_cp, x_cm, 0.08)
    scaled = static_margin(k * x_cp, k * x_cm, k * 0.08)

    np.testing.assert_allclose(scaled, base, rtol=ANALYTIC.rtol)


def test_history_uses_the_centre_of_mass_at_each_time() -> None:
    com = _centre_of_mass()
    t = np.array([0.0, 1.5, 3.0, 5.0])

    history = static_margin_history(t, x_cp=1.6, centre_of_mass=com, reference_diameter=0.08)

    np.testing.assert_allclose(history, (1.6 - com.station(t)) / 0.08, rtol=ANALYTIC.rtol)


def test_history_margin_grows_as_the_propellant_burns_off() -> None:
    # Propellant sits aft of the inert CG, so burning it moves the CM forward and the margin up.
    t = np.linspace(0.0, 3.0, 7)

    history = static_margin_history(
        t, x_cp=1.6, centre_of_mass=_centre_of_mass(), reference_diameter=0.08
    )

    assert np.all(np.diff(history) > 0.0)


def test_history_accepts_a_cp_that_varies_along_the_trajectory() -> None:
    com = _centre_of_mass()
    t = np.array([0.0, 1.0, 2.0])
    x_cp = np.array([1.60, 1.62, 1.65])

    history = static_margin_history(t, x_cp=x_cp, centre_of_mass=com, reference_diameter=0.08)

    np.testing.assert_allclose(history, (x_cp - com.station(t)) / 0.08, rtol=ANALYTIC.rtol)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), 0.0, -0.1])
def test_static_margin_rejects_a_non_finite_or_non_positive_caliber(bad: float) -> None:
    with pytest.raises(ConfigError):
        static_margin(1.2, 1.0, bad)
