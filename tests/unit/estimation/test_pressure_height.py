"""`isa_height` inverts the standard atmosphere; `height_std` turns a pressure error into metres."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.estimation.pressure_height import height_std, isa_height
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig

ISA = Isa(IsaConfig())
G0 = 9.80665


def test_isa_height_inverts_the_atmosphere_to_a_millimetre() -> None:
    heights = np.random.default_rng(0).uniform(-500.0, 40_000.0, 5000)
    pressure = ISA.state(heights).ambient_pressure
    assert np.abs(isa_height(pressure) - heights).max() < 1e-3


def test_sea_level_pressure_is_zero_height() -> None:
    assert isa_height(101325.0) == pytest.approx(0.0, abs=1e-3)


def test_height_std_is_the_slope_of_height_against_pressure() -> None:
    for h in (0.0, 3000.0, 12_000.0):
        p = float(ISA.state(np.array(h)).ambient_pressure)
        dp = 0.01
        slope = abs(isa_height(p + dp) - isa_height(p - dp)) / (2 * dp)
        assert height_std(p, 1.0) == pytest.approx(slope, rel=1e-3)


def test_height_std_at_sea_level_is_pressure_over_density_and_gravity() -> None:
    rho = float(ISA.state(np.array(0.0)).density)
    assert height_std(101325.0, 10.0) == pytest.approx(10.0 / (rho * G0), rel=1e-9)
