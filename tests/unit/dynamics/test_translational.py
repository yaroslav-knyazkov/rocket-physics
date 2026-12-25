"""Surroundings and the translational equation `m dv/dt = sum(F)` (architecture-eci-frames §6.1,
§6.2). Axes are North, East, Down; the stub models below are independent of the library's.
"""

from dataclasses import replace

import numpy as np
import pytest

from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.dynamics.translational import Air, ForceSources, make_point_rhs
from rocket_physics.models.atmosphere.constant import ConstantAtmosphere, ConstantAtmosphereConfig
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.state import point_state

G = 9.81
FRAME = LaunchFrame(earth="flat", latitude=39.0, elevation=100.0)
UP = np.array([[0.0, 0.0, -1.0]])
_ATMOSPHERE = ConstantAtmosphereConfig(density_kg_m3=1.2)


class _FlatGravity:
    def magnitude(self, altitude: np.ndarray) -> np.ndarray:
        return np.full_like(np.asarray(altitude, dtype=float), G)

    def direction(self, position: np.ndarray) -> np.ndarray:
        return np.array([0.0, 0.0, 1.0])


def _sources(*, thrust=0.0, drag=0.0, extra=(), air_velocity=None) -> ForceSources:
    return ForceSources(
        surroundings=Surroundings(FRAME, _FlatGravity(), air_velocity=air_velocity),
        thrust=lambda t: np.asarray(thrust),
        drag=lambda t, altitude, speed: np.asarray(drag) * np.ones_like(speed),
        extra_forces=extra,
    )


def _state(pos, vel, mass=2.0) -> np.ndarray:
    pos, vel = np.atleast_2d(pos), np.atleast_2d(vel)
    return np.hstack([pos, vel, np.full((pos.shape[0], 1), mass)])


def _rhs(sources: ForceSources, n: int = 1, mdot: float = 0.0):
    rhs = make_point_rhs(sources, lambda t: mdot, np.tile(UP, (n, 1)))
    return lambda t, y, step=0: rhs(t, y, step)


# -- surroundings ------------------------------------------------------------------------------


def test_surroundings_flat_earth_has_down_gravity_no_air_motion_and_altitude() -> None:
    air = Surroundings(FRAME, _FlatGravity()).at(0.0, np.array([[5.0, 6.0, -40.0]]))
    np.testing.assert_allclose(air.g, [[0.0, 0.0, G]])
    np.testing.assert_array_equal(air.v_air, np.zeros((1, 3)))
    np.testing.assert_allclose(air.altitude, [140.0])


def test_surroundings_air_velocity_comes_from_the_injected_callable() -> None:
    wind = lambda t, pos: np.tile([2.0, 0.0, 0.0], (pos.shape[0], 1))  # noqa: E731
    air = Surroundings(FRAME, _FlatGravity(), air_velocity=wind).at(0.0, np.zeros((3, 3)))
    np.testing.assert_allclose(air.v_air, np.tile([2.0, 0.0, 0.0], (3, 1)))


# -- translational equation --------------------------------------------------------------------


def test_free_fall_accelerates_down_at_g_and_position_changes_at_velocity() -> None:
    y = _state([0.0, 0.0, -50.0], [1.0, 2.0, 3.0])
    dy = _rhs(_sources())(0.0, y)
    np.testing.assert_allclose(dy[0, 0:3], [1.0, 2.0, 3.0])
    np.testing.assert_allclose(dy[0, 3:6], [0.0, 0.0, G])
    assert dy[0, 6] == 0.0


def test_mass_decreases_at_the_mass_flow_rate() -> None:
    dy = _rhs(_sources(), mdot=0.25)(0.0, _state([0, 0, 0], [0, 0, -10.0]))
    assert dy[0, 6] == -0.25


def test_thrust_acts_along_the_velocity_when_moving() -> None:
    y = _state([0, 0, 0], [30.0, 0.0, -40.0], mass=2.0)  # axis (0.6, 0, -0.8)
    dy = _rhs(_sources(thrust=100.0))(0.0, y)
    np.testing.assert_allclose(dy[0, 3:6], [30.0, 0.0, -40.0 + G])


def test_drag_decelerates_a_climb_and_a_descent() -> None:
    sources = _sources(drag=6.0)
    up = _rhs(sources)(0.0, _state([0, 0, -10.0], [0.0, 0.0, -20.0]))
    down = _rhs(sources)(0.0, _state([0, 0, -10.0], [0.0, 0.0, 20.0]))
    assert up[0, 5] == pytest.approx(G + 3.0)  # drag pulls down
    assert down[0, 5] == pytest.approx(G - 3.0)  # drag pulls up


def test_an_extra_force_changes_the_acceleration_by_exactly_force_over_mass() -> None:
    y = _state([0, 0, -10.0], [3.0, 0.0, -4.0], mass=2.0)  # the axis is (0.6, 0, -0.8)
    force = 5.0 * np.array([[0.6, 0.0, -0.8]])
    base = _rhs(_sources(thrust=10.0, drag=1.0))(0.0, y)
    pushed = _rhs(_sources(thrust=10.0, drag=1.0, extra=(lambda *args: force,)))(0.0, y)
    np.testing.assert_allclose(pushed[0, 3:6] - base[0, 3:6], force[0] / 2.0, atol=1e-14)


def test_the_step_index_reaches_the_extra_force() -> None:
    seen: list[int] = []

    def record(t, step, pos, vel, mass, air) -> np.ndarray:
        seen.append(step)
        return np.zeros((pos.shape[0], 3))

    rhs = make_point_rhs(_sources(extra=(record,)), lambda t: 0.0, UP)
    rhs(0.0, _state([0, 0, 0], [0, 0, 0]), 7)
    assert seen == [7]


def test_an_extra_force_gets_the_mass_and_the_air_the_force_evaluation_worked_out() -> None:
    seen: list[tuple[np.ndarray, Air]] = []

    def record(t, step, pos, vel, mass, air) -> np.ndarray:
        seen.append((mass, air))
        return np.zeros((pos.shape[0], 3))

    wind = lambda t, pos: np.tile([20.0, 0.0, 0.0], (pos.shape[0], 1))  # noqa: E731
    sources = replace(
        _sources(extra=(record,), air_velocity=wind), atmosphere=ConstantAtmosphere(_ATMOSPHERE)
    )
    make_point_rhs(sources, lambda t: 0.0, UP)(0.0, _state([0, 0, -10.0], [0, 0, -30.0], 3.5), 0)
    mass, air = seen[0]
    assert mass == pytest.approx([3.5])
    assert air.altitude == pytest.approx([110.0])
    assert air.v_rel[0] == pytest.approx([-20.0, 0.0, -30.0])
    assert air.speed == pytest.approx([np.hypot(20.0, 30.0)])
    assert air.state is not None and air.state.density == pytest.approx([1.2])


def test_the_atmosphere_is_asked_once_per_force_evaluation_for_drag_and_extra_forces() -> None:
    asked: list[np.ndarray] = []

    class Counting(ConstantAtmosphere):
        def state(self, altitude):
            asked.append(altitude)
            return super().state(altitude)

    sources = replace(
        _sources(extra=(lambda *args: np.zeros((1, 3)),)),
        atmosphere=Counting(_ATMOSPHERE),
        drag_in_air=lambda state, speed: state.density * speed,
    )
    make_point_rhs(sources, lambda t: 0.0, UP)(0.0, _state([0, 0, -10.0], [0, 0, -30.0]), 0)
    assert len(asked) == 1


def test_relative_velocity_not_ground_velocity_drives_drag_and_axis() -> None:
    """Rocket at rest on the ground in a 20 m/s wind from the north feels drag towards the south
    (the air moves north, so the rocket moves south relative to it)."""
    wind = lambda t, pos: np.tile([20.0, 0.0, 0.0], (pos.shape[0], 1))  # noqa: E731
    dy = _rhs(_sources(drag=6.0, air_velocity=wind))(0.0, _state([0, 0, 0], [0.0, 0.0, 0.0]))
    np.testing.assert_allclose(dy[0, 3:6], [3.0, 0.0, G])  # drag on the rocket points along +North


def test_batch_equals_single() -> None:
    y = np.vstack(
        [
            _state([0, 0, -5.0], [10.0, 0.0, -30.0], mass=2.0),
            _state([1, 2, -9.0], [0.0, 0.0, 0.0], mass=3.0),
            _state([0, 4, -1.0], [-5.0, 5.0, 12.0], mass=1.5),
        ]
    )
    sources = _sources(thrust=50.0, drag=2.0)
    batch = _rhs(sources, n=3)(0.3, y)
    for i in range(3):
        np.testing.assert_allclose(_rhs(sources)(0.3, y[i : i + 1])[0], batch[i], atol=1e-14)


def test_no_nan_at_rest_with_thrust() -> None:
    dy = _rhs(_sources(thrust=100.0, drag=0.0))(0.0, _state([0, 0, 0], [0, 0, 0]))
    assert np.isfinite(dy).all()
    np.testing.assert_allclose(dy[0, 3:6], [0.0, 0.0, -50.0 + G])  # thrust along the rail (up)


def test_layout_has_a_column_per_state_entry() -> None:
    assert point_state().n_state == _state([0, 0, 0], [0, 0, 0]).shape[1]
