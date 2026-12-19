"""Physical constants (§7): each carries an Implements:/Docs: back-reference to
dev/docs/latex/appendix/constants.tex (§8.3) so RP-007's checker can later verify code <-> paper
agreement.

Seam: the constant's value — a known-good external literal (CGPM 1901 / ISO 80000-3), not
something this test re-derives the way the module would.
"""

from rocket_physics import constants


def test_standard_gravity_matches_the_cgpm_1901_defined_value() -> None:
    assert constants.STANDARD_GRAVITY_M_S2 == 9.80665


# -- ISA constants (ISO 2533:1975 Table 1 / USSA-1976, Toronto Aerological Commission 1948) -----
# Only indirectly covered through isa.py's functional tests before this -- these pin the literal
# values themselves, per the module's own citations (constants.py docstrings).


def test_isa_sea_level_temperature_matches_iso_2533_table_1() -> None:
    assert constants.ISA_SEA_LEVEL_TEMPERATURE_K == 288.15


def test_isa_sea_level_pressure_matches_iso_2533_table_1() -> None:
    assert constants.ISA_SEA_LEVEL_PRESSURE_PA == 1.013250e5


def test_isa_dry_air_gas_constant_matches_iso_2533_table_1() -> None:
    assert constants.ISA_DRY_AIR_GAS_CONSTANT_J_KG_K == 287.05287


def test_isa_troposphere_lapse_rate_matches_the_layer_0_table_entry() -> None:
    assert constants.ISA_TROPOSPHERE_LAPSE_RATE_K_M == -0.0065


def test_isa_specific_heat_ratio_matches_the_toronto_aerological_commission_1948_value() -> None:
    assert constants.ISA_SPECIFIC_HEAT_RATIO == 1.40


# -- Sutherland viscosity constants (atmosphere.tex §model:atmosphere:viscosity) -----------------
# USSA-1976 Table 2 misprints S as 110 K; 110.4 K is the value confirmed against ISO 2533:1975
# and used by the paper -- these pin the literal values themselves.


def test_sutherland_reference_viscosity_matches_the_paper_value() -> None:
    assert constants.SUTHERLAND_REFERENCE_VISCOSITY_PA_S == 1.716e-5


def test_sutherland_reference_temperature_matches_the_paper_value() -> None:
    assert constants.SUTHERLAND_REFERENCE_TEMPERATURE_K == 273.15


def test_sutherland_constant_matches_the_iso_2533_confirmed_value_not_the_ussa_1976_erratum() -> (
    None
):
    assert constants.SUTHERLAND_CONSTANT_K == 110.4
