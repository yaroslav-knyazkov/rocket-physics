"""Independent re-derivation of the drag assembly (QA, RP-028).

`drag_buildup` is compared term by term against a second implementation written here straight
from the thesis equations as stated in `openrocket-aero-proposal.md` section 2 (friction 3.78-3.85,
fin pressure 3.89-3.93, base 3.94, parasitic 3.95/3.96, boattail 3.88, annulus steps). Only the
nose/shoulder pressure curve (`nose_pressure_cd`, tested on its own in RP-022) is reused: it needs
the Stoney tables, and what is checked here is how the assembly rescales and sums it.

Four geometries cover the cases that the structural tests in `test_openrocket_buildup.py` cannot
see (a wrong area ratio keeps a sum a sum): a clean body, a boattail with hollow lugs and airfoil
fins, a nose narrower than the reference diameter ahead of a shoulder, and the stepped vehicle.
Coasting and burning, Ma 0.1-3 (Ma = 1 itself is left out: which branch owns it is a convention).
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pytest
from tolerances import CROSSCHECK_OPENROCKET

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.models.aerodynamics.openrocket.buildup import drag_buildup
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference
from rocket_physics.models.aerodynamics.openrocket.nose_wave import nose_pressure_cd

RHO, SOUND, MU = 1.1, 340.0, 1.8e-5
MACH = np.array([0.1, 0.3, 0.7, 0.95, 0.999, 1.001, 1.05, 1.2, 1.5, 2.0, 3.0])
TERMS = (
    "friction",
    "nose_pressure",
    "transition_pressure",
    "base",
    "base_step",
    "fin_pressure",
    "parasitic",
)
_FIN = {
    "count": 3,
    "root_chord": 0.10,
    "tip_chord": 0.10,
    "semispan": 0.08,
    "sweep_length": 0.0577,
    "thickness": 0.0025,
    "profile": "square",
    "station": 1.0,
}

# Each case: the geometry config, the hand-listed body components
# (kind, length, fore diameter, aft diameter) and the motor exit area used when burning.
_CASES: dict[str, dict[str, Any]] = {
    "clean_rounded_fins_no_lug": {
        "config": {
            "fins": {**_FIN, "profile": "rounded"},
            "nose": {"length": 0.3, "base_diameter": 0.08, "shape": "conical"},
            "forward_tube": {"length": 1.3, "diameter": 0.08},
        },
        "parts": [("nose", 0.3, 0.0, 0.08), ("tube", 1.3, 0.08, 0.08)],
        "exit_area": 0.3 * math.pi / 4 * 0.08**2,
    },
    "boattail_airfoil_four_fins_hollow_lugs": {
        "config": {
            "fins": {
                "count": 4,
                "root_chord": 0.12,
                "tip_chord": 0.05,
                "semispan": 0.09,
                "sweep_length": 0.05,
                "thickness": 0.003,
                "profile": "airfoil",
                "station": 1.1,
            },
            "launch_lug": {
                "count": 3,
                "outer_diameter": 0.012,
                "inner_diameter": 0.006,
                "length": 0.006,
            },
            "nose": {"length": 0.35, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 1.2, "diameter": 0.1},
            "tail_transition": {"length": 0.06, "fore_diameter": 0.1, "aft_diameter": 0.07},
        },
        "parts": [("nose", 0.35, 0.0, 0.1), ("tube", 1.2, 0.1, 0.1), ("trans", 0.06, 0.1, 0.07)],
        "exit_area": 0.3 * math.pi / 4 * 0.07**2,
    },
    "narrow_nose_then_shoulder_five_fins_long_lug": {
        "config": {
            "fins": {**_FIN, "count": 5},
            "launch_lug": {"count": 2, "outer_diameter": 0.01, "length": 0.03},
            "nose": {"length": 0.25, "base_diameter": 0.06, "shape": "conical"},
            "forward_tube": {"length": 0.6, "diameter": 0.06},
            "mid_transition": {"length": 0.12, "fore_diameter": 0.06, "aft_diameter": 0.1},
            "aft_tube": {"length": 0.5, "diameter": 0.1},
        },
        "parts": [
            ("nose", 0.25, 0.0, 0.06),
            ("tube", 0.6, 0.06, 0.06),
            ("trans", 0.12, 0.06, 0.1),
            ("tube", 0.5, 0.1, 0.1),
        ],
        "exit_area": 0.3 * math.pi / 4 * 0.1**2,
    },
    "stepped_tail_two_boattails": {
        "config": {
            "fins": {**_FIN, "station": 1.2},
            "launch_lug": {"count": 2, "outer_diameter": 0.01, "length": 0.01},
            "nose": {"length": 0.30, "base_diameter": 0.08, "shape": "conical"},
            "forward_tube": {"length": 0.85, "diameter": 0.08},
            "mid_transition": {"length": 0.10, "fore_diameter": 0.08, "aft_diameter": 0.059},
            "aft_tube": {"length": 0.336, "diameter": 0.059},
            "tail_transition": {"length": 0.0361, "fore_diameter": 0.0572, "aft_diameter": 0.0483},
        },
        "parts": [
            ("nose", 0.30, 0.0, 0.08),
            ("tube", 0.85, 0.08, 0.08),
            ("trans", 0.10, 0.08, 0.059),
            ("tube", 0.336, 0.059, 0.059),
            ("trans", 0.0361, 0.0572, 0.0483),
        ],
        "exit_area": 0.3 * math.pi / 4 * 0.0483**2,
    },
}


# -- the second implementation -------------------------------------------------------------------


def _base(ma: np.ndarray) -> np.ndarray:  # (3.94)
    return np.where(ma <= 1.0, 0.12 + 0.13 * ma**2, 0.25 / ma)


def _stagnation(ma: np.ndarray) -> np.ndarray:  # (B.1), (B.2)
    q = np.where(
        ma <= 1.0,
        1 + ma**2 / 4 + ma**4 / 40,
        1.84 - 0.76 / ma**2 + 0.166 / ma**4 + 0.035 / ma**6,
    )
    return 0.85 * q


def _rounded_leading_edge(ma: np.ndarray) -> np.ndarray:  # (3.89)
    low = (1 - np.minimum(ma, 0.999) ** 2) ** -0.417 - 1
    return np.where(
        ma < 0.9,
        low,
        np.where(ma < 1.0, 1 - 1.785 * (ma - 0.9), 1.214 - 0.502 / ma**2 + 0.1095 / ma**4),
    )


def _friction_coefficient(ma: np.ndarray, length: float, roughness: float) -> np.ndarray:
    reynolds = RHO * ma * SOUND * length / MU
    ratio = roughness / length
    r_crit = 51.0 * ratio**-1.039  # (3.79)
    smooth = 1.0 / (1.5 * np.log(reynolds) - 5.6) ** 2  # (3.78), Re >= 1e4 on this grid
    rough = 0.032 * ratio**0.2  # (3.80)
    smooth_c = np.where(ma <= 1.0, smooth * (1 - 0.1 * ma**2), smooth / (1 + 0.15 * ma**2) ** 0.58)
    rough_c = np.where(ma <= 1.0, rough * (1 - 0.1 * ma**2), rough / (1 + 0.18 * ma**2))
    return np.where(reynolds > r_crit, np.maximum(rough_c, smooth_c), smooth_c)


def _reference_terms(case: dict[str, Any], burning: bool) -> dict[str, np.ndarray]:
    config = case["config"]
    parts = case["parts"]
    ma = MACH
    d_ref = max(max(p[2], p[3]) for p in parts)
    s_ref = math.pi / 4 * d_ref**2
    length = sum(p[1] for p in parts)
    fins = config["fins"]

    wetted = 0.0
    for kind, ell, d_fore, d_aft in parts:
        if kind == "nose":
            wetted += math.pi * d_aft / 2 * math.hypot(d_aft / 2, ell)
        elif kind == "tube":
            wetted += math.pi * d_fore * ell
        else:
            wetted += math.pi * (d_fore + d_aft) / 2 * math.hypot(ell, (d_fore - d_aft) / 2)
    mean_chord = (fins["root_chord"] + fins["tip_chord"]) / 2
    wetted_fins = 2 * fins["count"] * mean_chord * fins["semispan"]
    body_factor = (1 + 1 / (2 * length / d_ref)) * wetted
    fin_factor = (1 + 2 * fins["thickness"] / mean_chord) * wetted_fins
    friction = _friction_coefficient(ma, length, 20e-6) * (body_factor + fin_factor) / s_ref

    d_nose = parts[0][3]
    nose = nose_pressure_cd("conical", 0.0, parts[0][1] / d_nose, 0.0, ma)
    nose = nose * (math.pi / 4 * d_nose**2) / s_ref

    transition = np.zeros_like(ma)
    for kind, ell, d_fore, d_aft in parts[1:]:
        if kind != "trans":
            continue
        if d_aft > d_fore:  # shoulder: nose machinery on the area difference
            cd = nose_pressure_cd("conical", 0.0, ell / (d_aft - d_fore), 0.0, ma)
            transition += cd * math.pi / 4 * (d_aft**2 - d_fore**2) / s_ref
        else:  # boattail (3.88)
            gamma = ell / (d_fore - d_aft)
            f_gamma = 1.0 if gamma < 1 else 0.0 if gamma >= 3 else (3 - gamma) / 2
            transition += f_gamma * _base(ma) * math.pi / 4 * (d_fore**2 - d_aft**2) / s_ref

    last = parts[-1]
    d_base = last[3]
    base_area = math.pi / 4 * d_base**2 - (case["exit_area"] if burning else 0.0)
    base = _base(ma) * base_area / s_ref

    step = np.zeros_like(ma)
    for (k1, _, f1, a1), (_, _, f2, _) in zip(parts[:-1], parts[1:], strict=True):
        r_up = (f1 if k1 == "tube" else a1) / 2
        r_down = f2 / 2
        if abs(r_up - r_down) > 1e-12:
            step += _base(ma) * math.pi * (r_up**2 - r_down**2) / s_ref

    if fins["profile"] == "square":
        leading, trailing = _stagnation(ma), _base(ma)
    elif fins["profile"] == "rounded":
        leading, trailing = _rounded_leading_edge(ma), 0.5 * _base(ma)
    else:
        leading, trailing = _rounded_leading_edge(ma), 0.0 * ma
    sweep = math.atan(fins["sweep_length"] / fins["semispan"])
    fin_frontal = fins["count"] * fins["thickness"] * fins["semispan"]
    fin = (leading * math.cos(sweep) ** 2 + trailing) * fin_frontal / s_ref

    lug = config.get("launch_lug")
    if lug is None:
        parasitic = np.zeros_like(ma)
    else:
        outer, inner = lug["outer_diameter"], lug.get("inner_diameter", 0.0)
        slenderness = lug["length"] / outer
        area = math.pi * (outer / 2) ** 2 - math.pi * (inner / 2) ** 2 * max(1 - slenderness, 0.0)
        parasitic = (
            max(1.3 - 0.3 * slenderness, 1.0) * _stagnation(ma) * area * lug["count"] / s_ref
        )

    return {
        "friction": friction,
        "nose_pressure": nose,
        "transition_pressure": transition,
        "base": base,
        "base_step": step,
        "fin_pressure": fin,
        "parasitic": parasitic,
    }


# -- tests ---------------------------------------------------------------------------------------


def _ours(case: dict[str, Any], burning: bool):
    geometry = VehicleGeometry.model_validate(case["config"])
    flow = FlowReference.explicit(
        density=RHO,
        speed_of_sound=SOUND,
        dynamic_viscosity=MU,
        reference_length=geometry.total_length,
    )
    return drag_buildup(geometry, flow, MACH, burning=burning, motor_exit_area=case["exit_area"])


@pytest.mark.parametrize("burning", [False, True], ids=["coasting", "burning"])
@pytest.mark.parametrize("name", list(_CASES))
def test_every_term_matches_an_independent_assembly_from_the_equations(
    name: str, burning: bool
) -> None:
    case = _CASES[name]
    ours = _ours(case, burning)
    expected = _reference_terms(case, burning)

    for term in TERMS:
        np.testing.assert_allclose(
            getattr(ours, term),
            expected[term],
            rtol=CROSSCHECK_OPENROCKET.rtol,
            atol=1e-15,
            err_msg=f"{name}/{term}",
        )
    np.testing.assert_allclose(
        ours.total, sum(expected.values()), rtol=CROSSCHECK_OPENROCKET.rtol, err_msg=name
    )


def test_the_independent_cases_exercise_every_term() -> None:
    # Guards the guard: a case set in which a term is identically zero everywhere would let a
    # broken term through. Each term must be non-zero in at least one case.
    for term in TERMS:
        peak = max(
            float(np.max(np.abs(_reference_terms(case, False)[term]))) for case in _CASES.values()
        )
        assert peak > 1e-4, term
