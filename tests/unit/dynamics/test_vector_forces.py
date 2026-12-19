"""Vector forces and the point-mass rocket axis (architecture-eci-frames §6.2, §6.4).

Axes are North, East, Down, so "up" is -z.
"""

import ast
from pathlib import Path

import numpy as np

from rocket_physics.dynamics import forces
from rocket_physics.dynamics.axis import direction, norm, point_mass_axis
from rocket_physics.dynamics.forces import drag_vector, thrust_force, weight

UP = np.array([0.0, 0.0, -1.0])


def test_thrust_points_along_the_axis_with_the_given_magnitude() -> None:
    axis = np.array([[0.0, 0.0, -1.0], [0.6, 0.0, -0.8]])
    np.testing.assert_allclose(
        thrust_force(np.array([100.0, 50.0]), axis), [[0.0, 0.0, -100.0], [30.0, 0.0, -40.0]]
    )


def test_thrust_accepts_a_scalar_magnitude() -> None:
    np.testing.assert_allclose(thrust_force(np.asarray(10.0), UP[None, :]), [[0.0, 0.0, -10.0]])


def _unit(v_rel: np.ndarray) -> np.ndarray:
    return direction(v_rel, norm(v_rel))


def test_drag_opposes_the_relative_velocity_in_ascent_and_descent() -> None:
    v_rel = np.array([[0.0, 0.0, -50.0], [0.0, 0.0, 50.0]])  # climbing, falling
    out = drag_vector(np.array([10.0, 10.0]), _unit(v_rel))
    np.testing.assert_allclose(out, [[0.0, 0.0, 10.0], [0.0, 0.0, -10.0]])


def test_drag_has_the_magnitude_it_is_given_in_any_direction() -> None:
    out = drag_vector(np.array([10.0]), _unit(np.array([[3.0, 0.0, 4.0]])))
    np.testing.assert_allclose(out, [[-6.0, 0.0, -8.0]])


def test_drag_at_zero_relative_velocity_is_zero_not_nan() -> None:
    out = drag_vector(np.array([0.0]), _unit(np.zeros((1, 3))))
    np.testing.assert_array_equal(out, np.zeros((1, 3)))


def test_direction_is_the_unit_vector_and_zero_below_the_rest_speed() -> None:
    v_rel = np.array([[3.0, 0.0, -4.0], [1e-9, 0.0, 0.0], [0.0, 0.0, 0.0]])
    np.testing.assert_allclose(_unit(v_rel), [[0.6, 0.0, -0.8], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]])
    np.testing.assert_allclose(norm(v_rel), [5.0, 1e-9, 0.0])


def test_weight_is_mass_times_gravity() -> None:
    out = weight(np.array([2.0]), np.array([[0.0, 0.0, 9.8]]))
    np.testing.assert_allclose(out, [[0.0, 0.0, 19.6]])


def test_axis_is_the_unit_relative_velocity() -> None:
    v_rel = np.array([[3.0, 0.0, -4.0], [0.0, 20.0, 0.0]])
    rail = np.array([UP, UP])
    out = point_mass_axis(_unit(v_rel), rail)
    np.testing.assert_allclose(out, [[0.6, 0.0, -0.8], [0.0, 1.0, 0.0]])


def test_axis_falls_back_to_the_rail_direction_at_rest_and_is_never_nan() -> None:
    rail_dir = np.array([0.6, 0.0, -0.8])
    v_rel = np.array([[0.0, 0.0, 0.0], [1e-9, 0.0, 0.0], [0.0, 5.0, 0.0]])
    out = point_mass_axis(_unit(v_rel), np.tile(rail_dir, (3, 1)))
    assert np.isfinite(out).all()
    np.testing.assert_allclose(out[0], rail_dir)
    np.testing.assert_allclose(out[1], rail_dir)
    np.testing.assert_allclose(out[2], [0.0, 1.0, 0.0])


def test_batch_equals_single() -> None:
    v_rel = np.array([[3.0, 1.0, -4.0], [0.0, 0.0, 0.0], [-2.0, 2.0, 5.0]])
    rail = np.tile(UP, (3, 1))
    batch = point_mass_axis(_unit(v_rel), rail)
    for i in range(3):
        np.testing.assert_array_equal(
            batch[i], point_mass_axis(_unit(v_rel[i : i + 1]), rail[i : i + 1])[0]
        )


def test_forces_module_knows_nothing_about_earth_or_wind() -> None:
    tree = ast.parse(Path(forces.__file__).read_text(encoding="utf-8"))
    imported = {
        alias.name
        for node in ast.walk(tree)
        if isinstance(node, ast.Import)
        for alias in node.names
    } | {node.module or "" for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)}
    forbidden = ("surroundings", "frames", "wind", "gravity", "atmosphere")
    assert not [name for name in imported if any(word in name for word in forbidden)]
