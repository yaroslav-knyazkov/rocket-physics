"""`models/aerodynamics/barrowman.py` -- a pure L1 helper (§4.1), NOT part of `AeroModel`'s
protocol and NOT registered in `models/registry.py` (§22 D3, user-approved resolution): it has no
`AeroModel`-shaped adapter class, only a function that turns vehicle geometry into the two numbers
`models/aerodynamics/linearized.py::LinearizedAeroConfig` needs, `c_z_alpha` and `x_cp`
(aerodynamics.tex §model:aerodynamics:coefficients, lines 145-166) -- an analytical *source* for
those coefficients, not an alternative model of its own standing.

This function's own `geometry` parameter is a plain `Mapping[str, float]`, independent of
`Rocket.geometry`'s actual type (`config/rocket.py`) -- which, as of RP-017
(OpenRocket-aerodynamics stage), is the typed `VehicleGeometry` (`config/geometry.py`), not a
schema-free dict. Nothing in `src/` calls this helper with a `VehicleGeometry` yet; a later
ticket (RP-018) is expected to build this small nose/fin key-value mapping *from* a
`VehicleGeometry`'s own derived properties, not to retype this parameter. Until then, this
docstring documents the small, specific set of keys this function itself understands and ignores
everything else. Only two components of the full build-up are implemented: the nose and the fin
set --
conical-transition and cylindrical-section terms are not modelled here (cylindrical sections
contribute `0` by the same slender-body theory, per the external sources that §model:
aerodynamics:coefficients cites rather than spells out numerically -- see the module-level
constants below; transitions are future work, not a bug: omitting an unsupported key contributes
`0`, the same as a true cylindrical section would).

Docs: dev/docs/latex/models/aerodynamics.tex (§8.1, RP-007); `\\restodo{}` for `c_m_alpha`/
`c_m_q`/damping, which this helper does not touch."""

from __future__ import annotations

import math
from collections.abc import Mapping

_NOSE_SLOPE = 2.0  # Barrowman 1967 / Niskanen's OpenRocket doc (both cited by aerodynamics.tex
# §model:aerodynamics:coefficients, lines 145-166, which gives only the general component-sum
# structure, not this numeric value): any smooth pointed nose contributes exactly 2.
_NOSE_X_CP_FRACTION = 2.0 / 3.0  # Barrowman 1967 (cone profile): x_bar = (2/3) * L_n aft of the
# nose tip -- same not-spelled-out-in-the-latex-prose caveat as _NOSE_SLOPE above.

# Geometry keys this helper understands, grouped by the component they describe. A component's
# term is included only when every key in its group is present in `geometry`; a missing group
# contributes 0, same as an unmodelled (e.g. cylindrical or conical-transition) component would.
_NOSE_KEYS = ("nose_length",)
_FIN_KEYS = (
    "fin_count",
    "fin_semispan",
    "fin_root_chord",
    "fin_tip_chord",
    "fin_midchord_sweep_length",
    "fin_root_radius",
    "fin_station",
)


def barrowman_coefficients(geometry: Mapping[str, float]) -> dict[str, float]:
    """`Rocket.geometry` (nose/fin dict) -> `{"c_z_alpha": ..., "x_cp": ...}`, Barrowman's
    component build-up (aerodynamics.tex §model:aerodynamics:coefficients, lines 145-166, for the
    general component-sum structure this follows; the specific nose/fin numeric formulas below
    come directly from Barrowman's thesis and Niskanen's OpenRocket documentation, both cited
    there, not transcribed from the latex prose itself, which does not spell them out).

    Recognised keys, all optional -- a component's term is included only when every key in its
    group is present, and contributes `0` to both the slope sum and the weighted station mean
    otherwise (the same as an unmodelled or truly cylindrical component):

    - Nose (`_NOSE_KEYS`): `nose_length` -- a smooth pointed nose's own centre of pressure is
      `(2/3) * nose_length` measured aft from the nose tip (a cone profile; other profiles, e.g.
      a tangent ogive's `0.466 * nose_length`, are not distinguished by this helper).
    - Fin set (`_FIN_KEYS`): `fin_count` (N), `fin_semispan` (s), `fin_root_chord` (c_r),
      `fin_tip_chord` (c_t), `fin_midchord_sweep_length` (l_m), `fin_root_radius` (r_t, the body
      radius at the fin root), and `fin_station` -- this helper does not compute the fins' true
      midchord station from more primitive geometry, so the caller supplies it directly as
      `fin_station` (measured aft from the nose tip, the same axis as `x_cp`).
    - `reference_diameter` (d_ref) is required whenever the fin group is present (the nose term
      is a fixed slope of `2.0` and never reads it); an empty `geometry`, or nose-only geometry,
      returns without needing `d_ref` at all.

    Conical transitions and plain cylindrical sections are not modelled: the former is future
    work, the latter genuinely contributes `0` per the spec, so omitting both keys groups has the
    same effect as including a cylindrical-section term would.
    """
    d_ref = geometry.get("reference_diameter")
    contributions: list[tuple[float, float]] = []  # (slope, station) pairs

    if all(key in geometry for key in _NOSE_KEYS):
        nose_length = geometry["nose_length"]
        contributions.append((_NOSE_SLOPE, _NOSE_X_CP_FRACTION * nose_length))

    if all(key in geometry for key in _FIN_KEYS):
        n = geometry["fin_count"]
        s = geometry["fin_semispan"]
        c_r = geometry["fin_root_chord"]
        c_t = geometry["fin_tip_chord"]
        l_m = geometry["fin_midchord_sweep_length"]
        r_t = geometry["fin_root_radius"]
        station = geometry["fin_station"]

        k_fb = 1.0 + r_t / (s + r_t)
        numerator = k_fb * 4.0 * n * (s / d_ref) ** 2
        denominator = 1.0 + math.sqrt(1.0 + (2.0 * l_m / (c_r + c_t)) ** 2)
        contributions.append((numerator / denominator, station))

    total_slope = sum(slope for slope, _ in contributions)
    if total_slope == 0.0:
        return {"c_z_alpha": 0.0, "x_cp": 0.0}

    weighted_station = sum(slope * station for slope, station in contributions) / total_slope
    return {"c_z_alpha": total_slope, "x_cp": weighted_station}
