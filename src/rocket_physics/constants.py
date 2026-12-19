"""Physical constants, each cross-referenced to `dev/docs/latex/appendix/constants.tex` (§8.3).

Every constant below is a known-good external literal (an SI/CGPM-defined value or a measured
physical quantity with a citable source), never a value re-derived the way a model would compute
it — that is what makes `tests/unit/test_constants.py` a real check rather than a tautology.

Note for RP-007 (the docs<->code checker, `tools/check_model_docs.py`): §8.3's `Implements:`/
`Docs:` convention is specified for a *function* docstring. A bare constant has no docstring
container, so the back-reference below is a plain comment carrying the same two literal lines —
the checker must be able to find them outside a triple-quoted string too.
"""

from __future__ import annotations

# Implements: eq:appendix:standard-gravity
# Docs: dev/docs/latex/appendix/constants.tex
# Exact by definition (3rd CGPM, 1901; ISO 80000-3) — not a measured/rounded value.
STANDARD_GRAVITY_M_S2: float = 9.80665

# Docs: dev/docs/latex/appendix/constants.tex (R_E)
# WGS84 semi-major axis: the equatorial radius, not a mean radius (m).
EARTH_EQUATORIAL_RADIUS_M: float = 6378137.0

# Docs: dev/docs/latex/appendix/constants.tex (§sec:appendix:constants:atmosphere, line 74)
# ISO 2533:1975 Table 1 / USSA-1976 — sea-level standard temperature (K).
ISA_SEA_LEVEL_TEMPERATURE_K: float = 288.15

# Docs: dev/docs/latex/appendix/constants.tex (§sec:appendix:constants:atmosphere, line 75)
# ISO 2533:1975 Table 1 / USSA-1976 — sea-level standard pressure (Pa).
ISA_SEA_LEVEL_PRESSURE_PA: float = 1.013250e5

# Docs: dev/docs/latex/appendix/constants.tex (§sec:appendix:constants:atmosphere, line 77)
# ISO 2533:1975 Table 1 — specific gas constant for dry air (J/(kg*K)), R_d, NOT the universal
# gas constant and NOT R_v (water vapour's own specific gas constant, a different value).
# Given to the standard's own eight significant figures rather than the common "287.05" rounding.
ISA_DRY_AIR_GAS_CONSTANT_J_KG_K: float = 287.05287

# Docs: dev/docs/latex/appendix/constants.tex (§sec:appendix:constants:atmosphere, layer table,
# line 98: layer 0, H_b = 0 m, L_b = -6.5 K/km). Negative: temperature falls with height. This is
# layer 0's (troposphere's) lapse rate only — the layer table carries six more for later layers,
# none of which this constant represents.
ISA_TROPOSPHERE_LAPSE_RATE_K_M: float = -0.0065

# Docs: dev/docs/latex/appendix/constants.tex (§sec:appendix:constants:atmosphere, line 78)
# Specific heat ratio (gamma) for air, dimensionless — Toronto Aerological Commission, 1948.
# Used by the speed-of-sound relation a = sqrt(gamma * R * T_a) (atmosphere.tex, Speed of sound).
ISA_SPECIFIC_HEAT_RATIO: float = 1.40

# Docs: dev/docs/latex/models/atmosphere.tex (§model:atmosphere:viscosity, "Viscosity" subsection)
# Sutherland's law reference viscosity for air (Pa*s), mu_ref, evaluated at T_ref below.
SUTHERLAND_REFERENCE_VISCOSITY_PA_S: float = 1.716e-5

# Docs: dev/docs/latex/models/atmosphere.tex (§model:atmosphere:viscosity, "Viscosity" subsection)
# Sutherland's law reference temperature for air (K), T_ref, at which mu_ref above is defined.
SUTHERLAND_REFERENCE_TEMPERATURE_K: float = 273.15

# Docs: dev/docs/latex/models/atmosphere.tex (§model:atmosphere:viscosity, "Viscosity" subsection)
# Sutherland constant for air (K), S. USSA-1976 Table 2 misprints this as 110 K, a documented
# erratum; 110.4 K is the value confirmed against ISO 2533:1975 and used by the paper.
SUTHERLAND_CONSTANT_K: float = 110.4
