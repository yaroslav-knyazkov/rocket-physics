"""The Python-float forms the fast planar step uses equal the array forms (alpha-drag, D1)."""

import math

import numpy as np
import pytest

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.lifting import BuildupLiftingAero
from rocket_physics.models.aerodynamics.openrocket.axial import (
    axial_multiplier,
    axial_multiplier_float,
)


def _geometry() -> VehicleGeometry:
    return VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.1},
            "fins": {
                "count": 3,
                "root_chord": 0.1,
                "tip_chord": 0.05,
                "semispan": 0.08,
                "sweep_length": 0.0,
                "thickness": 0.004,
                "profile": "square",
                "station": 0.3,
            },
        }
    )


ALPHAS = [0.0, 1e-9, 0.01, 0.2, 0.2967, 0.35, 0.7853, 0.7855, 1.2, math.pi / 2, 2.0, 3.0, math.pi]
MACHS = [0.0, 0.02, 0.05, 0.3, 0.8, 0.95, 1.2, 1.5, 2.0, 3.0]


@pytest.mark.parametrize("alpha", ALPHAS + [-0.1, 3.3])
def test_axial_multiplier_float_equals_the_array_form(alpha: float) -> None:
    assert axial_multiplier_float(alpha) == pytest.approx(
        float(axial_multiplier(np.array([alpha]))[0]), abs=1e-14
    )


@pytest.mark.parametrize("mach", MACHS)
def test_normal_force_float_equals_the_array_form(mach: float) -> None:
    aero = BuildupLiftingAero(_geometry())
    for alpha in ALPHAS:
        c_n, x_cp = aero.normal_force_float(np.array([mach]), alpha)
        c_n_ref, x_cp_ref = aero.normal_force(np.array([mach]), np.array([alpha]))
        assert c_n == pytest.approx(c_n_ref.item(), rel=1e-12, abs=1e-14)
        assert x_cp == pytest.approx(x_cp_ref.item(), rel=1e-11, abs=1e-12)


@pytest.mark.parametrize("mach", [3.5, -0.1, float("nan")])
def test_normal_force_float_refuses_a_mach_the_build_up_does_not_cover(mach: float) -> None:
    with pytest.raises(ModelError):
        BuildupLiftingAero(_geometry()).normal_force_float(np.array([mach]), 0.1)
