"""QA of alpha-drag: fast planar vs the plane-locked 6DOF reference with the new physics (build-up
`BuildupLiftingAero` of rocket U, `OpenRocketAxial`), across alpha 0..180 deg incl. tail-first."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))

from test_planar_fast import (  # noqa: E402
    DOWN,
    E_H,
    RTOL,
    _both,
    _models,
    _states,
    _world,
)

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.dynamics.loads import OpenRocketAxial
from rocket_physics.models.aerodynamics.lifting import BuildupLiftingAero


def _rocket_u() -> VehicleGeometry:
    return VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.30, "base_diameter": 0.08, "shape": "haack", "shape_parameter": 0},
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


def _rigid():  # type: ignore[no-untyped-def]
    return _models(
        lifting=BuildupLiftingAero(_rocket_u()),
        axial=OpenRocketAxial(lambda m: 0.3 + 0.1 * np.asarray(m, dtype=float)),
    )


PITCHES = [float(p) for p in np.linspace(-3.1, 3.1, 25)]


@pytest.mark.parametrize("pitch", PITCHES)
def test_one_member_equals_reference_over_the_full_alpha_range(pitch: float) -> None:
    fast, slow = _both(_rigid(), _world(), _states([pitch]))
    scale = np.maximum(np.abs(slow).max(axis=0), 1e-12)
    assert np.all(np.isfinite(fast))
    assert (np.abs(fast - slow) / scale).max() < RTOL


def test_many_members_equal_reference_over_the_full_alpha_range() -> None:
    fast, slow = _both(_rigid(), _world(), _states(PITCHES))
    scale = np.maximum(np.abs(slow).max(axis=0), 1e-12)
    assert (np.abs(fast - slow) / scale).max() < RTOL


def test_tail_first_velocity_equals_reference() -> None:
    y = _states(PITCHES)
    y[:, 3:6] *= -1.0  # reverse the velocity: the nose now trails for most pitches
    # keep the states at the given pitch; alpha_t spans the whole 0..180 deg
    fast, slow = _both(_rigid(), _world(), y)
    scale = np.maximum(np.abs(slow).max(axis=0), 1e-12)
    assert np.all(np.isfinite(fast))
    assert (np.abs(fast - slow) / scale).max() < RTOL


def test_exactly_tail_first_alpha_180_is_finite_and_equal() -> None:
    # axis along -velocity: pitch such that x_b = -v_hat
    v_hat = 0.3 * E_H - 0.9 * DOWN
    v_hat /= np.linalg.norm(v_hat)
    # x_b = cos(p) E_H - sin(p) DOWN ; want x_b = -v_hat -> cos p = -v.E_H, sin p = v.DOWN
    pitch = float(np.arctan2(v_hat @ DOWN, -(v_hat @ E_H)))
    y = _states([pitch])
    fast, slow = _both(_rigid(), _world(), y)
    assert np.all(np.isfinite(fast)) and np.all(np.isfinite(slow))
    scale = np.maximum(np.abs(slow).max(axis=0), 1e-12)
    assert (np.abs(fast - slow) / scale).max() < RTOL
