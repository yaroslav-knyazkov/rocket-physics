"""models/thrust/grain.py: propellant grain inertia (thrust.tex, Inertia of the propellant).

Closed forms: a solid cylinder, a thin shell, and a hollow cylinder as a solid one minus its core.
"""

import numpy as np
import pytest

from rocket_physics.errors import ModelError
from rocket_physics.models.thrust.grain import (
    core_burner_inner_radius,
    end_burner_length,
    hollow_cylinder_inertia,
)

RHO = 1800.0  # kg/m^3
R_O, LENGTH = 0.027, 0.30


def test_a_solid_cylinder_has_the_textbook_inertia() -> None:
    ixx, iyy = hollow_cylinder_inertia(2.0, R_O, 0.0, LENGTH)
    assert ixx == pytest.approx(0.5 * 2.0 * R_O**2)
    assert iyy == pytest.approx(2.0 * (R_O**2 / 4 + LENGTH**2 / 12))


def test_a_thin_shell_has_the_textbook_inertia() -> None:
    ixx, iyy = hollow_cylinder_inertia(2.0, R_O, R_O, LENGTH)
    assert ixx == pytest.approx(2.0 * R_O**2)
    assert iyy == pytest.approx(2.0 * (R_O**2 / 2 + LENGTH**2 / 12))


def test_a_hollow_cylinder_is_a_solid_one_minus_its_core() -> None:
    r_i = 0.011
    mass = RHO * np.pi * (R_O**2 - r_i**2) * LENGTH
    outer = RHO * np.pi * R_O**2 * LENGTH
    core = RHO * np.pi * r_i**2 * LENGTH
    ixx, iyy = hollow_cylinder_inertia(mass, R_O, r_i, LENGTH)
    ixx_o, iyy_o = hollow_cylinder_inertia(outer, R_O, 0.0, LENGTH)
    ixx_c, iyy_c = hollow_cylinder_inertia(core, r_i, 0.0, LENGTH)
    assert ixx == pytest.approx(ixx_o - ixx_c)
    assert iyy == pytest.approx(iyy_o - iyy_c)


def test_an_empty_grain_has_no_inertia() -> None:
    assert hollow_cylinder_inertia(0.0, R_O, R_O, LENGTH) == (0.0, 0.0)


def test_core_burner_radius_is_the_initial_core_when_full_and_the_outer_radius_when_empty() -> None:
    r_i0 = 0.010
    full = RHO * np.pi * (R_O**2 - r_i0**2) * LENGTH
    assert core_burner_inner_radius(full, R_O, LENGTH, RHO) == pytest.approx(r_i0)
    assert core_burner_inner_radius(0.0, R_O, LENGTH, RHO) == pytest.approx(R_O)


def test_core_burner_radius_grows_as_the_propellant_burns() -> None:
    masses = np.linspace(1.0, 0.0, 6)
    radius = core_burner_inner_radius(masses, R_O, LENGTH, RHO)
    assert np.all(np.diff(radius) > 0.0)


def test_core_burner_rejects_more_propellant_than_fits_in_the_cylinder() -> None:
    too_much = 1.01 * RHO * np.pi * R_O**2 * LENGTH
    with pytest.raises(ModelError):
        core_burner_inner_radius(too_much, R_O, LENGTH, RHO)


def test_end_burner_length_is_the_volume_over_the_cross_section() -> None:
    mass = 1.5
    assert end_burner_length(mass, R_O, RHO) == pytest.approx(mass / (RHO * np.pi * R_O**2))
    assert end_burner_length(0.0, R_O, RHO) == 0.0


def test_end_burner_inertia_shrinks_to_zero_with_the_grain() -> None:
    masses = np.array([1.5, 0.75, 0.0])
    lengths = end_burner_length(masses, R_O, RHO)
    ixx, iyy = hollow_cylinder_inertia(masses, R_O, 0.0, lengths)
    assert np.all(np.diff(ixx) < 0.0) and np.all(np.diff(iyy) < 0.0)
    assert ixx[-1] == iyy[-1] == 0.0
