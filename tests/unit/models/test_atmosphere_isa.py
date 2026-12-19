"""models/atmosphere/isa.py: the full standard atmosphere (USSA-1976 layers, to 84.852 km).

Reference numbers are the published US Standard Atmosphere 1976 table (NOAA-S/T 76-1562), listed
against *geometric* altitude; the `geometric` config is checked against them. Below 11 km the
old single-layer formula is repeated here and the new code must reproduce it bit for bit.
"""

import numpy as np
import pytest

from rocket_physics.models.atmosphere.isa import Isa, IsaConfig, geopotential_height
from rocket_physics.models.protocols import AtmosphereModel

R = 287.05287
G0 = 9.80665

# USSA-1976 published values by geometric altitude: km -> (T [K], p [Pa], rho [kg/m^3]).
USSA_1976 = {
    20: (216.650, 5529.3, 8.891e-2),
    30: (226.509, 1197.0, 1.841e-2),
    50: (270.650, 79.779, 1.0269e-3),
    80: (198.639, 1.0525, 1.846e-5),
}


def _old_troposphere(h: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    t = 288.15 + -0.0065 * h
    p = 101325.0 * (t / 288.15) ** (-G0 / (-0.0065 * R))
    return t, p, p / (R * t)


def test_isa_satisfies_the_atmosphere_model_protocol() -> None:
    assert isinstance(Isa(IsaConfig()), AtmosphereModel)


def test_below_11_km_the_result_is_bit_identical_to_the_single_layer_formula() -> None:
    h = np.linspace(0.0, 11000.0, 111)
    t, p, rho = _old_troposphere(h)
    state = Isa(IsaConfig()).state(h)
    np.testing.assert_array_equal(state.ambient_temperature, t)
    np.testing.assert_array_equal(state.ambient_pressure, p)
    np.testing.assert_array_equal(state.density, rho)


def test_sea_level_matches_the_standard() -> None:
    state = Isa(IsaConfig()).state(np.array([0.0]))
    np.testing.assert_allclose(state.ambient_temperature, [288.15])
    np.testing.assert_allclose(state.ambient_pressure, [101325.0])
    np.testing.assert_allclose(state.density, [1.225], rtol=1e-6)
    np.testing.assert_allclose(state.speed_of_sound, [340.294], rtol=1e-6)


@pytest.mark.parametrize("km", sorted(USSA_1976))
def test_geometric_altitude_matches_the_published_ussa_1976_table(km: int) -> None:
    t, p, rho = USSA_1976[km]
    state = Isa(IsaConfig(altitude_kind="geometric")).state(np.array([km * 1000.0]))
    assert state.ambient_temperature[0] == pytest.approx(t, abs=0.005)
    assert state.ambient_pressure[0] == pytest.approx(p, rel=2e-4)
    assert state.density[0] == pytest.approx(rho, rel=5e-4)


def test_thirty_kilometres_is_no_longer_the_linear_extrapolation() -> None:
    # The single-layer formula gave 44 % too little density here.
    rho_old = _old_troposphere(np.array([30000.0]))[2][0]
    rho = Isa(IsaConfig()).state(np.array([30000.0])).density[0]
    assert rho == pytest.approx(0.018012, rel=1e-4)  # geopotential 30 km
    assert rho_old < 0.6 * rho


def test_layer_bases_hold_the_published_pressures() -> None:
    # USSA-1976 base pressures of layers 2 to 6 (geopotential km 20, 32, 47, 51, 71).
    heights = np.array([20000.0, 32000.0, 47000.0, 51000.0, 71000.0])
    expected = [5474.889, 868.0187, 110.9063, 66.93887, 3.956420]
    state = Isa(IsaConfig()).state(heights)
    np.testing.assert_allclose(state.ambient_pressure, expected, rtol=1e-5)


def test_temperature_pressure_and_density_are_continuous_across_every_layer_base() -> None:
    isa = Isa(IsaConfig())
    for base in (11000.0, 20000.0, 32000.0, 47000.0, 51000.0, 71000.0, 84852.0):
        below = isa.state(np.array([base - 1e-6]))
        above = isa.state(np.array([base + 1e-6]))
        np.testing.assert_allclose(above.ambient_temperature, below.ambient_temperature, rtol=1e-9)
        np.testing.assert_allclose(above.ambient_pressure, below.ambient_pressure, rtol=1e-9)
        np.testing.assert_allclose(above.density, below.density, rtol=1e-9)


def test_density_falls_monotonically_from_sea_level_to_far_above_the_top() -> None:
    h = np.linspace(0.0, 300000.0, 3001)
    density = Isa(IsaConfig()).state(h).density
    assert np.all(np.isfinite(density))
    assert np.all(np.diff(density) < 0.0)


def test_above_the_top_the_temperature_stays_at_its_last_value() -> None:
    state = Isa(IsaConfig()).state(np.array([84852.0, 90000.0, 200000.0]))
    np.testing.assert_allclose(state.ambient_temperature, 186.946)
    np.testing.assert_allclose(state.speed_of_sound, state.speed_of_sound[0])


def test_above_the_top_pressure_decays_with_the_isothermal_scale_height() -> None:
    state = Isa(IsaConfig()).state(np.array([90000.0, 100000.0]))
    scale_height = R * 186.946 / G0
    ratio = state.ambient_pressure[1] / state.ambient_pressure[0]
    assert ratio == pytest.approx(np.exp(-10000.0 / scale_height), rel=1e-9)


def test_geopotential_height_is_a_bit_less_than_geometric() -> None:
    assert geopotential_height(np.array([10000.0]))[0] == pytest.approx(9984.3, abs=0.1)
    assert geopotential_height(np.array([0.0]))[0] == 0.0


def test_the_shape_of_the_input_is_kept() -> None:
    isa = Isa(IsaConfig())
    assert isa.state(np.zeros((2, 3))).density.shape == (2, 3)
    assert isa.state(np.array(5000.0)).density.shape == ()


def test_mixed_layers_in_one_batch_match_one_by_one_calls() -> None:
    isa = Isa(IsaConfig())
    h = np.array([100000.0, 0.0, 25000.0, 60000.0, 15000.0])
    batch = isa.state(h).density
    singles = [isa.state(np.array([x])).density[0] for x in h]
    np.testing.assert_array_equal(batch, singles)


def test_a_nan_altitude_gives_nan_in_every_field() -> None:
    for kind in ("geopotential", "geometric"):
        state = Isa(IsaConfig(altitude_kind=kind)).state(np.array([np.nan, 1000.0]))
        for field in (
            state.density,
            state.ambient_pressure,
            state.ambient_temperature,
            state.speed_of_sound,
        ):
            assert np.isnan(field[0]) and np.isfinite(field[1])


def test_infinite_geometric_altitude_is_the_limit_of_the_conversion() -> None:
    state = Isa(IsaConfig(altitude_kind="geometric")).state(np.array([np.inf]))
    assert state.ambient_temperature[0] == pytest.approx(186.946)
    assert state.density[0] == 0.0
    assert geopotential_height(np.array([np.inf]))[0] == 6356766.0


def test_a_site_below_sea_level_stays_in_the_first_layer() -> None:
    state = Isa(IsaConfig()).state(np.array([-500.0]))
    assert state.ambient_temperature[0] == pytest.approx(288.15 + 0.0065 * 500.0)
    assert state.ambient_pressure[0] > 101325.0
