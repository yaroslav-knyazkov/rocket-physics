"""dynamics/forces.py: `drag_force`, the standard aerodynamic-drag magnitude. The vector forces
are tested in `test_vector_forces.py`."""

from __future__ import annotations

import numpy as np

from rocket_physics.dynamics.forces import drag_force


def test_drag_force_matches_the_standard_dynamic_pressure_formula() -> None:
    # 0.5 * rho * V^2 * A_ref * Cd = 0.5 * 1.225 * 10**2 * 0.02 * 0.5 = 0.6125 N
    result = drag_force(density=1.225, speed=10.0, reference_area=0.02, drag_coefficient=0.5)
    assert result == 0.6125


def test_drag_force_is_zero_at_zero_speed() -> None:
    assert drag_force(density=1.225, speed=0.0, reference_area=0.02, drag_coefficient=0.5) == 0.0


def test_drag_force_broadcasts_over_an_ensemble_array() -> None:
    speed = np.array([0.0, 10.0, 20.0])
    result = drag_force(density=1.225, speed=speed, reference_area=0.02, drag_coefficient=0.5)
    np.testing.assert_allclose(result, [0.0, 0.6125, 2.45])
