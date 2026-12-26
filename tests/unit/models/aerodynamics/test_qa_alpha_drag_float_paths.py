"""QA re-check of alpha-drag D1: the scalar paths equal the array paths, refuse the same input."""

from __future__ import annotations

import math

import numpy as np
import pytest

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.dynamics.loads import OpenRocketAxial
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.lifting import BuildupLiftingAero
from rocket_physics.models.aerodynamics.openrocket.axial import (
    axial_multiplier,
    axial_multiplier_float,
)


def _lift() -> BuildupLiftingAero:
    return BuildupLiftingAero(
        VehicleGeometry.model_validate(
            {
                "nose": {
                    "length": 0.30,
                    "base_diameter": 0.08,
                    "shape": "haack",
                    "shape_parameter": 0,
                },
                "forward_tube": {"length": 1.3221, "diameter": 0.08},
                "fins": {
                    "count": 3,
                    "root_chord": 0.10,
                    "tip_chord": 0.10,
                    "semispan": 0.08,
                    "sweep_length": 0.0577,
                    "thickness": 0.0025,
                    "profile": "square",
                    "station": 1.5221,
                },
            }
        )
    )


MACHS = [0.0, 0.05, 0.9, 1.5, 3.0]
ALPHAS = [0.0, math.pi / 2, math.pi, 17 * math.pi / 180]


def test_float_paths_equal_array_paths_on_a_random_grid() -> None:
    lift = _lift()
    rng = np.random.default_rng(1)
    machs = MACHS + list(rng.uniform(0.0, 3.0, 400))
    alphas = ALPHAS + list(rng.uniform(0.0, math.pi, 400))
    for m in machs:
        for a in alphas[:8] + list(rng.uniform(0.0, math.pi, 4)):
            c_n, x_cp = lift.normal_force(np.array([m]), np.array([a]))
            f_n, f_x = lift.normal_force_float(np.array(m), a)
            assert f_n == pytest.approx(float(c_n[0]), rel=1e-12, abs=1e-12), (m, a)
            assert f_x == pytest.approx(float(x_cp[0]), rel=1e-12, abs=1e-12), (m, a)
    for a in alphas:
        assert axial_multiplier_float(a) == pytest.approx(
            float(axial_multiplier(np.array(a))), abs=1e-12
        )
    for a in rng.uniform(-0.2, math.pi + 0.2, 500):
        assert axial_multiplier_float(float(a)) == pytest.approx(
            float(axial_multiplier(np.array(a))), abs=1e-12
        )


def test_axial_at_float_equals_call() -> None:
    ax = OpenRocketAxial(lambda m: 0.3 + 0.1 * np.asarray(m, dtype=float))
    for m in MACHS:
        for a in ALPHAS:
            assert ax.at_float(np.array(m), a) == pytest.approx(
                float(ax(np.array([m]), np.array([a]))[0]), rel=1e-12, abs=1e-12
            )


@pytest.mark.parametrize("bad", [3.0001, 3.5, -0.1, float("nan"), float("inf")])
def test_float_path_refuses_what_the_array_path_refuses(bad: float) -> None:
    lift = _lift()
    with pytest.raises(ModelError):
        lift.normal_force(np.array([bad]), np.array([0.1]))
    with pytest.raises(ModelError):
        lift.normal_force_float(np.array(bad), 0.1)
