"""models/atmosphere/wyoming_sounding.py: the experimental data-source tier.

Seam: `WyomingSoundingAtmosphere(WyomingSoundingAtmosphereConfig(height_m=..., pressure_pa=...,
temperature_k=..., mixing_ratio=...)).state(altitude) -> AtmosphereState`. This module is pure
(L1, §4.1) and never reads a file itself (`tests/test_layering.py` bans `pathlib`/`os`/`sys`/
network imports from L0-L4 outright) -- the config below is built from a handful of the real
fixture's own rows (`tests/data/wyoming_sounding_sample.csv`, itself a verbatim subsample of the
real balloon-telemetry CSV the user supplied), already converted to SI by hand, the same
conversion `loaders/wyoming_sounding_csv.py` applies -- real values, not synthesized. The file-
reading/unit-conversion path itself is exercised separately in
`tests/unit/loaders/test_wyoming_sounding_csv.py`.

The between-row interpolation expected values below were computed independently, in a standalone
calculation using two of those real rows and the atmosphere.tex formulas (log-linear pressure,
linear T/w, virtual-temperature density, ISA's speed-of-sound relation) -- not by calling this
adapter.
"""

import numpy as np
import pydantic
import pytest

from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.atmosphere.wyoming_sounding import (
    WyomingSoundingAtmosphere,
    WyomingSoundingAtmosphereConfig,
)
from rocket_physics.models.protocols import AtmosphereModel

# Five real rows from tests/data/wyoming_sounding_sample.csv, hand-converted to SI:
# h=491 m:   972.4 hPa / 0.4 C / 3.72 g/kg
# h=643 m:   954.1 hPa / -1.5 C / 3.60 g/kg
# h=5030 m:  545.6 hPa / -16.1 C / 1.22 g/kg
# h=11063 m: 225.8 hPa / -62.0 C / 0.02 g/kg
# h=16078 m (fixture's real max): 100.0 hPa / -62.7 C / 0.00 g/kg
_CONFIG = WyomingSoundingAtmosphereConfig(
    height_m=[491.0, 643.0, 5030.0, 11063.0, 16078.0],
    pressure_pa=[97240.0, 95410.0, 54560.0, 22580.0, 10000.0],
    temperature_k=[273.55, 271.65, 257.05, 211.15, 210.45],
    mixing_ratio=[0.00372, 0.00360, 0.00122, 0.00002, 0.0],
)


def _adapter() -> WyomingSoundingAtmosphere:
    return WyomingSoundingAtmosphere(_CONFIG)


def test_wyoming_sounding_satisfies_the_atmosphere_model_protocol() -> None:
    assert isinstance(_adapter(), AtmosphereModel)


def test_wyoming_sounding_rejects_mismatched_array_lengths() -> None:
    with pytest.raises(pydantic.ValidationError):
        WyomingSoundingAtmosphereConfig(
            height_m=[491.0, 643.0],
            pressure_pa=[97240.0],
            temperature_k=[273.55, 271.65],
            mixing_ratio=[0.00372, 0.00360],
        )


def test_wyoming_sounding_reproduces_its_own_first_row_exactly() -> None:
    # h=491 m: p_a=97240.0 Pa, T_a=273.55 K, w=0.00372 kg/kg, then T_v=T_a*(1+0.608*w),
    # rho=p_a/(R*T_v), a=sqrt(gamma*R*T_a), computed independently of this adapter:
    # rho=1.2355638035850507, a=331.56091088048964.
    state = _adapter().state(np.array([491.0]))
    np.testing.assert_allclose(state.ambient_pressure, [97240.0])
    np.testing.assert_allclose(state.ambient_temperature, [273.55])
    np.testing.assert_allclose(state.density, [1.2355638035850507], rtol=1e-9)
    np.testing.assert_allclose(state.speed_of_sound, [331.56091088048964], rtol=1e-9)


def test_wyoming_sounding_interpolates_between_its_first_two_rows() -> None:
    # h=550 m, bracketed by the config's first two real rows (h=491 and h=643) -- the log-linear
    # pressure, linear T/w, virtual-temperature density and speed-of-sound values below were
    # independently hand-computed from those two rows' own converted values and the formula, not
    # by calling this adapter.
    state = _adapter().state(np.array([550.0]))
    np.testing.assert_allclose(state.ambient_pressure, [96525.53964158606], rtol=1e-9)
    np.testing.assert_allclose(state.ambient_temperature, [272.81249999999994], rtol=1e-9)
    np.testing.assert_allclose(state.density, [1.2298359682848186], rtol=1e-9)
    np.testing.assert_allclose(state.speed_of_sound, [331.11365954249754], rtol=1e-9)


def test_wyoming_sounding_falls_back_to_isa_above_its_own_top() -> None:
    # Config's max height is 16078 m; querying above it should delegate the WHOLE state to
    # Isa, not reimplement it -- confirmed by comparing against calling
    # Isa directly, not a literal.
    altitude = np.array([17000.0])
    wyoming_state = _adapter().state(altitude)
    isa_state = Isa(IsaConfig()).state(altitude)
    np.testing.assert_array_equal(wyoming_state.density, isa_state.density)
    np.testing.assert_array_equal(wyoming_state.ambient_pressure, isa_state.ambient_pressure)
    np.testing.assert_array_equal(wyoming_state.ambient_temperature, isa_state.ambient_temperature)
    np.testing.assert_array_equal(wyoming_state.speed_of_sound, isa_state.speed_of_sound)


def test_a_standard_day_sounding_is_continuous_where_it_hands_over_to_isa() -> None:
    heights = np.arange(0.0, 16001.0, 500.0)
    standard = Isa(IsaConfig()).state(heights)
    sounding = WyomingSoundingAtmosphere(
        WyomingSoundingAtmosphereConfig(
            height_m=list(heights),
            pressure_pa=list(standard.ambient_pressure),
            temperature_k=list(standard.ambient_temperature),
            mixing_ratio=[0.0] * len(heights),
        )
    )
    below = sounding.state(np.array([16000.0])).density
    above = sounding.state(np.array([16000.001])).density
    np.testing.assert_allclose(above, below, rtol=1e-6)


def test_the_real_sample_jumps_by_about_one_percent_in_density_at_its_top() -> None:
    # The sample day is colder than standard at 16 km (210.45 K against 216.65 K): the hand-over
    # to ISA is not matched to the measurement, so the state jumps by the day's own deviation.
    below = _adapter().state(np.array([16078.0]))
    above = _adapter().state(np.array([16078.001]))
    assert above.density[0] / below.density[0] - 1.0 == pytest.approx(-0.0129, abs=0.001)


def test_wyoming_sounding_clamps_to_its_lowest_sample_below_its_own_bottom() -> None:
    # User-confirmed decision: below the config's minimum height (491 m), this adapter clamps to
    # the lowest sample's own (pressure, temperature, mixing_ratio) rather than falling back to
    # ISA -- an earlier version did fall back to ISA here, but the user rejected it after
    # comparing the two at h=491 m: ISA gives ~11.8 C there vs. the real sounding's ~0.4 C, an
    # ~11.4 K discontinuity right at the boundary. So a query below the bottom must reproduce
    # EXACTLY the same values as querying exactly at the lowest sample (h=491 m), computed
    # through the same humidity-correction/density/speed-of-sound path, not a separate branch.
    altitude = np.array([200.0])
    clamped_state = _adapter().state(altitude)
    lowest_sample_state = _adapter().state(np.array([491.0]))
    np.testing.assert_array_equal(clamped_state.density, lowest_sample_state.density)
    np.testing.assert_array_equal(
        clamped_state.ambient_pressure, lowest_sample_state.ambient_pressure
    )
    np.testing.assert_array_equal(
        clamped_state.ambient_temperature, lowest_sample_state.ambient_temperature
    )
    np.testing.assert_array_equal(clamped_state.speed_of_sound, lowest_sample_state.speed_of_sound)
    # And those values are themselves the fixture's own first row, hand-converted (see
    # test_wyoming_sounding_reproduces_its_own_first_row_exactly).
    np.testing.assert_allclose(clamped_state.ambient_pressure, [97240.0])
    np.testing.assert_allclose(clamped_state.ambient_temperature, [273.55])


def test_wyoming_sounding_supports_a_batch_of_altitudes_spanning_all_three_regimes() -> None:
    # One below the config's bottom (clamped), one exact row, one interpolated, one above the
    # top (ISA fallback).
    altitude = np.array([200.0, 491.0, 550.0, 17000.0])
    state = _adapter().state(altitude)
    assert state.density.shape == (4,)
    # Below-bottom (index 0) clamps to the same values as the exact-row query (index 1).
    np.testing.assert_allclose(
        state.ambient_pressure[0:3], [97240.0, 97240.0, 96525.53964158606], rtol=1e-9
    )
    np.testing.assert_allclose(
        state.ambient_temperature[0:3], [273.55, 273.55, 272.81249999999994], rtol=1e-9
    )

    isa_state = Isa(IsaConfig()).state(altitude[[3]])
    np.testing.assert_array_equal(state.density[[3]], isa_state.density)
    np.testing.assert_array_equal(state.ambient_pressure[[3]], isa_state.ambient_pressure)
