"""An actuator in the flight of the point mass: its force is one of the extra forces."""

from __future__ import annotations

import numpy as np
import pytest
from flight_helpers import FlatGravity, G, run_along_rail

from rocket_physics.actuators.airbrake import AirbrakeActuator
from rocket_physics.actuators.interface import Loads, VehicleState
from rocket_physics.actuators.point_mass import point_mass_force
from rocket_physics.dynamics.axis import norm
from rocket_physics.dynamics.forces import weight
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.dynamics.translational import Air, ForceSources, total_force
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.models.aerodynamics.airbrake import ConstantAirbrake, ConstantAirbrakeConfig
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.numerics.grid import make_step_grid
from rocket_physics.types.frames import LaunchFrame


class SideForce:
    """A toy actuator: a constant push to the East, and a moment if asked for one."""

    max_step = np.inf

    def __init__(self, newtons: float, moment: bool = False) -> None:
        self.makes_moment = moment
        self._newtons = newtons
        self.seen: list[VehicleState] = []

    def command(self, t: float, value: float) -> None:
        self._newtons = value

    def reset(self) -> None:
        self._newtons = 0.0

    def initial_state(self, vehicle: VehicleState) -> np.ndarray:
        return np.zeros(0)

    def state_rate(self, vehicle: VehicleState, state: np.ndarray) -> np.ndarray:
        return np.zeros(0)

    def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads:
        self.seen.append(vehicle)
        force = np.zeros_like(vehicle.velocity_air)
        force[..., 1] = self._newtons
        return Loads(force=force, moment=np.zeros_like(force))


class AlongForce(SideForce):
    """The same toy, but its push is along the airflow, so the point mass accepts it."""

    def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads:
        self.seen.append(vehicle)
        force = self._newtons * vehicle.velocity_air / np.linalg.norm(vehicle.velocity_air)
        return Loads(force=force, moment=np.zeros_like(force))


def _open_brake() -> AirbrakeActuator:
    brake = AirbrakeActuator(ConstantAirbrake(ConstantAirbrakeConfig(delta_cd=0.5)), 0.01, 2.0)
    brake.command(0.0, 1.0)
    return brake


ISA = Isa(IsaConfig())
SURROUNDINGS = Surroundings(LaunchFrame(earth="flat", latitude=39.0, elevation=0.0), FlatGravity())


def _ask(actuator: SideForce, pos, vel, mass=(2.0,), atmosphere=ISA) -> np.ndarray:
    """What `point_mass_force(actuator)` answers in the air a force evaluation would give."""
    pos, vel, mass = np.array(pos), np.array(vel), np.array(mass)
    where = SURROUNDINGS.at(0.0, pos)
    v_rel = vel - where.v_air
    air = Air(where.altitude, v_rel, norm(v_rel), atmosphere.state(where.altitude))
    return point_mass_force(actuator)(0.0, 0, pos, vel, mass, air)


def test_an_actuator_force_across_the_axis_is_refused() -> None:
    with pytest.raises(ModelError, match="along its axis"):
        run_along_rail(
            make_step_grid(0.0, 1.0, max_step=0.01),
            mass=4.0,
            pos0=(0.0, 0.0, -1000.0),
            speed0=50.0,  # moving up the rail axis; a push to the East is across it
            gravity=FlatGravity(0.0),
            atmosphere=ISA,
            extra_forces=(point_mass_force(SideForce(10.0)),),
        )


def _windy_sources(thrust: float = 0.0, drag_k: float = 0.0) -> ForceSources:
    """A point mass in a wind, with the open air brake as its one extra force."""
    return ForceSources(
        Surroundings(
            LaunchFrame(earth="flat", latitude=39.0, elevation=0.0),
            FlatGravity(),
            air_velocity=lambda t, pos: np.tile([6.0, -4.0, 1.0], (len(pos), 1)),
        ),
        thrust=lambda t: thrust,
        drag=lambda t, h, v: drag_k * v**2,
        extra_forces=(point_mass_force(_open_brake()),),
        atmosphere=ISA,
    )


def test_an_air_brake_in_a_wind_passes_and_pulls_against_the_airflow() -> None:
    pos, vel, mass = np.array([[0.0, 0.0, -500.0]]), np.array([[20.0, 5.0, -80.0]]), np.array([2.0])
    force = total_force(_windy_sources(), 5.0, 0, pos, vel, mass, lambda v_hat: v_hat)
    pull = force - weight(mass, np.array([[0.0, 0.0, G]]))
    v_rel = vel - np.array([[6.0, -4.0, 1.0]])
    assert np.sum(pull * v_rel) < 0.0


def test_in_a_windy_flight_everything_but_gravity_is_along_the_axis() -> None:
    sources = _windy_sources(thrust=300.0, drag_k=0.02)
    rng = np.random.default_rng(1)
    mass = np.array([3.0])
    for step in range(20):
        pos = rng.normal(0.0, 100.0, (1, 3)) + [0.0, 0.0, -800.0]
        vel = rng.normal(0.0, 60.0, (1, 3))
        axis = vel - sources.surroundings.at(0.0, pos).v_air
        axis = axis / norm(axis)[:, np.newaxis]
        force = total_force(sources, 5.0, step, pos, vel, mass, lambda v_hat: v_hat)
        rest = force - weight(mass, np.array([[0.0, 0.0, G]]))
        assert norm(np.cross(rest, axis))[0] <= 1e-9 * norm(rest)[0]


def test_the_force_is_the_same_when_asked_twice() -> None:
    actuator = SideForce(3.0)
    pos, vel = [[0.0, 0.0, -500.0]], [[10.0, 0.0, -50.0]]
    assert np.array_equal(_ask(actuator, pos, vel), _ask(actuator, pos, vel))


def test_the_actuator_is_told_the_air_around_it_and_the_mass() -> None:
    actuator = SideForce(1.0)
    _ask(actuator, [[0.0, 0.0, -2000.0]], [[0.0, 0.0, -100.0]], mass=(7.5,))
    seen = actuator.seen[0]
    assert seen.velocity_air[0] == pytest.approx([0.0, 0.0, -100.0])
    assert seen.density[0] == pytest.approx(1.0066, rel=1e-3)  # ISA, 2000 m
    assert seen.mach[0] == pytest.approx(100.0 / 332.5, rel=1e-3)
    assert seen.alpha[0] == 0.0
    assert seen.mass[0] == 7.5


def test_in_a_flight_the_actuator_gets_the_mass_that_burns_off() -> None:
    actuator = AlongForce(1.0)
    run_along_rail(
        make_step_grid(0.0, 1.0, max_step=0.1),
        mass=5.0,
        pos0=(0.0, 0.0, -1000.0),
        speed0=50.0,
        mass_flow_rate=lambda t: 1.0,
        atmosphere=ISA,
        extra_forces=(point_mass_force(actuator),),
    )
    masses = [float(v.mass[0]) for v in actuator.seen]
    assert masses[0] == 5.0 and min(masses) < 4.2 and not np.isnan(masses).any()


def test_an_actuator_needs_an_atmosphere_in_the_flight() -> None:
    with pytest.raises(ModelError, match="atmosphere"):
        run_along_rail(
            make_step_grid(0.0, 0.1, max_step=0.1),
            pos0=(0.0, 0.0, -1000.0),
            extra_forces=(point_mass_force(SideForce(1.0)),),
        )


def test_the_point_mass_refuses_an_actuator_that_makes_a_moment() -> None:
    with pytest.raises(ConfigError, match="moment"):
        point_mass_force(SideForce(1.0, moment=True))
