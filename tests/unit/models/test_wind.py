"""Wind adapters: vectors in North, East, Down, given as the direction the wind blows FROM
(degrees clockwise from North), heights above the ground.
"""

import numpy as np
import pytest
from pydantic import ValidationError

from rocket_physics.models.protocols import WindModel
from rocket_physics.models.wind.profile import ProfileWind, ProfileWindConfig
from rocket_physics.models.wind.uniform import UniformWind, UniformWindConfig, wind_vector

H = np.array([0.0, 100.0])
T = np.array([0.0, 1.0])


@pytest.mark.parametrize(
    ("from_deg", "expected"),
    [
        (0.0, [-5.0, 0.0, 0.0]),  # from the North, blows towards the South
        (90.0, [0.0, -5.0, 0.0]),  # from the East
        (180.0, [5.0, 0.0, 0.0]),
        (270.0, [0.0, 5.0, 0.0]),
    ],
)
def test_wind_blows_away_from_the_direction_it_comes_from(from_deg, expected) -> None:
    np.testing.assert_allclose(wind_vector(5.0, from_deg), expected, atol=1e-12)


def test_uniform_wind_is_the_same_everywhere() -> None:
    wind = UniformWind(UniformWindConfig(speed_m_s=4.0, direction_from_deg=45.0))
    assert isinstance(wind, WindModel)
    out = wind.velocity(H, T)
    assert out.shape == (2, 3)
    np.testing.assert_allclose(out[0], out[1])
    np.testing.assert_allclose(np.linalg.norm(out, axis=-1), 4.0)
    assert out[0, 0] < 0 and out[0, 1] < 0  # from the north-east


def test_uniform_wind_rejects_a_negative_speed() -> None:
    with pytest.raises(ValidationError):
        UniformWindConfig(speed_m_s=-1.0, direction_from_deg=0.0)


def _profile(**kw) -> ProfileWind:
    cfg = {
        "heights_m": [0.0, 100.0, 300.0],
        "speeds_m_s": [2.0, 6.0, 6.0],
        "directions_from_deg": [270.0, 270.0, 180.0],
    }
    return ProfileWind(ProfileWindConfig(**{**cfg, **kw}))


def test_profile_interpolates_the_components_not_the_angle() -> None:
    out = _profile().velocity(np.array([200.0]), np.array([0.0]))[0]
    expected = 0.5 * (wind_vector(6.0, 270.0) + wind_vector(6.0, 180.0))
    np.testing.assert_allclose(out, expected)


def test_profile_holds_the_end_values_outside_the_table() -> None:
    wind = _profile()
    out = wind.velocity(np.array([-50.0, 1e5]), np.array([0.0, 0.0]))
    np.testing.assert_allclose(out[0], wind_vector(2.0, 270.0))
    np.testing.assert_allclose(out[1], wind_vector(6.0, 180.0))


def test_profile_does_not_wrap_the_angle_the_long_way() -> None:
    wind = _profile(
        heights_m=[0.0, 100.0], speeds_m_s=[5.0, 5.0], directions_from_deg=[350.0, 10.0]
    )
    out = wind.velocity(np.array([50.0]), np.array([0.0]))[0]
    # the midpoint of two vectors 20 degrees apart is shorter than the vectors, not turned 180
    np.testing.assert_allclose(out, [-5.0 * np.cos(np.radians(10.0)), 0.0, 0.0], atol=1e-12)


def test_profile_keeps_the_batch_shape() -> None:
    out = _profile().velocity(np.zeros((2, 4)), np.zeros((2, 4)))
    assert out.shape == (2, 4, 3)


@pytest.mark.parametrize(
    "bad",
    [
        {"heights_m": [0.0, 0.0, 300.0]},
        {"heights_m": [300.0, 100.0, 0.0]},
        {"speeds_m_s": [2.0, 6.0]},
        {"speeds_m_s": [2.0, -6.0, 6.0]},
        {"directions_from_deg": [270.0]},
        {"heights_m": []},
    ],
)
def test_profile_rejects_a_bad_table(bad) -> None:
    with pytest.raises(ValidationError):
        _profile(**bad)
