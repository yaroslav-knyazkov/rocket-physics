"""An actuator in the flight of the point mass: its force is one of the extra forces."""

from __future__ import annotations

import numpy as np
import pytest
from flight_helpers import FlatGravity, run_along_rail

from rocket_physics.actuators.interface import Loads, VehicleState
from rocket_physics.actuators.point_mass import point_mass_force
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.errors import ConfigError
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

    def initial_state(self, vehicle: VehicleState) -> np.ndarray:
        return np.zeros(0)

    def state_rate(self, vehicle: VehicleState, state: np.ndarray) -> np.ndarray:
        return np.zeros(0)

    def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads:
        self.seen.append(vehicle)
        force = np.zeros_like(vehicle.velocity_air)
        force[..., 1] = self._newtons
        return Loads(force=force, moment=np.zeros_like(force))


def _wrap(actuator: SideForce):
    surroundings = Surroundings(
        LaunchFrame(earth="flat", latitude=39.0, elevation=0.0), FlatGravity()
    )
    return point_mass_force(actuator, surroundings, Isa(IsaConfig()))


def test_a_side_force_acts_in_the_flight_without_any_change_to_it() -> None:
    mass, newtons, t_end = 4.0, 10.0, 2.0
    result = run_along_rail(
        make_step_grid(0.0, t_end, max_step=0.01),
        mass=mass,
        pos0=(0.0, 0.0, -1000.0),
        speed0=0.0,
        gravity=FlatGravity(0.0),
        extra_forces=(_wrap(SideForce(newtons)),),
    )
    assert result.trajectory.y[0, -1, 4] == pytest.approx(newtons * t_end / mass, rel=1e-12)


def test_the_force_is_the_same_when_asked_twice() -> None:
    actuator = SideForce(3.0)
    force = _wrap(actuator)
    pos, vel = np.array([[0.0, 0.0, -500.0]]), np.array([[10.0, 0.0, -50.0]])
    assert np.array_equal(force(1.0, 0, pos, vel), force(1.0, 0, pos, vel))


def test_the_actuator_is_told_the_air_around_it() -> None:
    actuator = SideForce(1.0)
    _wrap(actuator)(0.0, 0, np.array([[0.0, 0.0, -2000.0]]), np.array([[0.0, 0.0, -100.0]]))
    seen = actuator.seen[0]
    assert seen.velocity_air[0] == pytest.approx([0.0, 0.0, -100.0])
    assert seen.density[0] == pytest.approx(1.0066, rel=1e-3)  # ISA, 2000 m
    assert seen.mach[0] == pytest.approx(100.0 / 332.5, rel=1e-3)
    assert seen.alpha[0] == 0.0


def test_the_point_mass_refuses_an_actuator_that_makes_a_moment() -> None:
    with pytest.raises(ConfigError, match="moment"):
        _wrap(SideForce(1.0, moment=True))
