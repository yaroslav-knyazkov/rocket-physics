"""models/gravity/inverse_square.py: gravity magnitude that weakens with height,
g(h) = g0 (R_E / (R_E + h))^2, for use with the flat-Earth direction."""

import numpy as np
import pytest

from rocket_physics.constants import EARTH_EQUATORIAL_RADIUS_M, STANDARD_GRAVITY_M_S2
from rocket_physics.models.gravity.composite import CompositeGravity
from rocket_physics.models.gravity.flat_earth_direction import (
    FlatEarthDirection,
    FlatEarthDirectionConfig,
)
from rocket_physics.models.gravity.inverse_square import (
    InverseSquareGravityMagnitude,
    InverseSquareGravityMagnitudeConfig,
)
from rocket_physics.models.protocols import GravityMagnitudeModel
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters


def _gravity() -> InverseSquareGravityMagnitude:
    return InverseSquareGravityMagnitude(InverseSquareGravityMagnitudeConfig())


def test_it_satisfies_the_gravity_magnitude_protocol() -> None:
    assert isinstance(_gravity(), GravityMagnitudeModel)


def test_at_sea_level_it_is_the_standard_value() -> None:
    np.testing.assert_array_equal(_gravity().magnitude(np.array([0.0])), [STANDARD_GRAVITY_M_S2])


def test_it_is_weaker_by_three_tenths_of_a_percent_at_10_km() -> None:
    # Report: "0.3 % at 10 km". Series: 2 h/R_E - 3 (h/R_E)^2 = 0.31358 % - 0.00074 %.
    ratio = _gravity().magnitude(np.array([10000.0]))[0] / STANDARD_GRAVITY_M_S2
    assert ratio == pytest.approx(1.0 - 0.0031284, abs=2e-6)


def test_it_matches_a_hand_computed_value_at_100_km() -> None:
    # 9.80665 * (6378137 / 6478137)^2 = 9.50623 m/s^2 (the standard's own table, which uses a
    # smaller radius, says 9.505 at 100 km: the two differ by 0.01 %).
    value = _gravity().magnitude(np.array([100000.0]))[0]
    assert value == pytest.approx(9.50623, abs=2e-5)


def test_it_falls_off_as_the_inverse_square_of_the_distance_from_the_centre() -> None:
    h = np.array([0.0, 50000.0, 400000.0])
    g = _gravity().magnitude(h)
    r = EARTH_EQUATORIAL_RADIUS_M + h
    np.testing.assert_allclose(g * r**2, g[0] * r[0] ** 2, rtol=1e-12)


def test_it_decreases_monotonically_and_keeps_the_input_shape() -> None:
    g = _gravity().magnitude(np.linspace(0.0, 80000.0, 40).reshape(4, 10))
    assert g.shape == (4, 10)
    assert np.all(np.diff(g.reshape(-1)) < 0.0)


def test_the_sea_level_value_and_radius_can_be_configured() -> None:
    config = InverseSquareGravityMagnitudeConfig(sea_level_m_s2=9.8, earth_radius_m=6.371e6)
    value = InverseSquareGravityMagnitude(config).magnitude(np.array([6.371e6]))[0]
    assert value == pytest.approx(9.8 / 4.0)


def test_surface_value_differs_from_mu_over_radius_squared_by_the_centrifugal_part() -> None:
    # mu_E / R_E^2 is the pure attraction at the equator; the standard value is what a scale
    # shows, so the report scales to it. The gap is under 0.1 %.
    attraction = 3.986004418e14 / EARTH_EQUATORIAL_RADIUS_M**2
    assert attraction == pytest.approx(9.7983, abs=1e-4)
    assert (STANDARD_GRAVITY_M_S2 - attraction) / STANDARD_GRAVITY_M_S2 < 1e-3


def test_it_is_registered_and_composes_with_the_flat_earth_direction() -> None:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    entry = registry.get("gravity_magnitude", "inverse-square")
    magnitude = entry.factory(entry.config_model())
    gravity = CompositeGravity(magnitude, FlatEarthDirection(FlatEarthDirectionConfig()))
    assert gravity.magnitude(np.array([10000.0]))[0] < STANDARD_GRAVITY_M_S2
    np.testing.assert_array_equal(gravity.direction(np.zeros(3)), [0.0, 0.0, 1.0])
