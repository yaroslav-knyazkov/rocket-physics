"""DE-B1: 6DOF flights. Scenario-level tests turn the demo scenario into a 6DOF one with clearly
TEST-ONLY rigid-body numbers; the body-level tests fly a bare rigid body (no air or an air whose
effect is known) through `run_flight` with `SixDof`, so each checks one equation against its
analytic answer. Axes are North, East, Down; the demo rail points East."""

from __future__ import annotations

import math
import tomllib
import warnings
from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from flight_helpers import FlatGravity

from rocket_physics.actuators.reaction_wheels import ReactionWheels
from rocket_physics.actuators.rigid_body import attach_actuator
from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.attitude import rotation_matrix
from rocket_physics.dynamics.loads import BodyDragAxial, RigidBodyModels, ThrustGeometry
from rocket_physics.dynamics.models import SixDof
from rocket_physics.dynamics.rail import rail_attitude, rail_plane_normal
from rocket_physics.errors import ModelError
from rocket_physics.models.actuation.reaction_wheel import Wheel
from rocket_physics.models.aerodynamics.lifting import NormalForceTable, TableLiftingAero
from rocket_physics.models.atmosphere.constant import ConstantAtmosphere, ConstantAtmosphereConfig
from rocket_physics.models.mass.properties import (
    MassProperties,
    MassPropertiesConfig,
    PrincipalMoments,
)
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.numerics.grid import make_step_grid
from rocket_physics.simulations.flight import run_flight, run_flight_from_scenario
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.results import SimulationResult
from rocket_physics.types.state import sixdof_state

DEMO = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"

#: TEST-ONLY numbers: a stiff, well-damped, stable rocket (CP 0.4 m behind the CG).
TEST_RIGID_BODY = {
    "c_mq": -25.0,
    "c_lp": -0.5,
    "normal_force": "table",
    "normal_force_table": {"mach": [0.0, 3.0], "c_n_alpha": [12.0] * 2, "x_cp": [1.0] * 2},
}
HEADWIND = {"name": "uniform", "params": {"speed_m_s": 8.0, "direction_from_deg": 90.0}}
CROSSWIND = {"name": "uniform", "params": {"speed_m_s": 6.0, "direction_from_deg": 0.0}}


def _data(dynamics: str, *, wind: dict[str, Any] | None = None) -> dict[str, Any]:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["dynamics"] = dynamics
    if wind is not None:
        data["environment"]["wind"] = wind
    data["rocket"]["rigid_body"] = dict(TEST_RIGID_BODY)
    data["motor"]["propellant_inertia"] = {"roll": 0.0004, "pitch": 0.02}
    return data


def _run(data: dict[str, Any], duration: float) -> SimulationResult:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")  # a rocket falling back nose-up warns; not what is tested
        return run_flight_from_scenario(
            Scenario.validate(data), registry, flight_duration_s=duration
        )


# -- the same rocket as the planar model, and where it differs ----------------------------------


def test_without_crosswind_or_misalignment_6dof_is_the_planar_flight() -> None:
    planar = _run(_data("planar", wind=HEADWIND), 12.0)
    sixdof = _run(_data("6dof", wind=HEADWIND), 12.0)
    assert sixdof.trajectory.layout == sixdof_state()
    assert sixdof.trajectory.y.shape == planar.trajectory.y.shape
    np.testing.assert_allclose(sixdof.trajectory.y, planar.trajectory.y, rtol=1e-9, atol=1e-8)
    assert sixdof.metrics["apogee"] == pytest.approx(planar.metrics["apogee"], rel=1e-10)


@pytest.fixture(scope="module")
def crosswind_flight() -> SimulationResult:
    return _run(_data("6dof", wind=CROSSWIND), 8.0)


def test_a_crosswind_moves_a_6dof_rocket_out_of_the_plane(
    crosswind_flight: SimulationResult,
) -> None:
    planar = _run(_data("planar", wind=CROSSWIND), 8.0)
    sixdof = crosswind_flight
    normal = rail_plane_normal(90.0)  # the wind blows along it
    assert np.max(np.abs(planar.trajectory.y[0, :, 0:3] @ normal)) < 1e-9
    assert np.max(np.abs(sixdof.trajectory.y[0, :, 0:3] @ normal)) > 1.0
    assert np.max(np.abs(sixdof.trajectory.aux["beta"][0])) > 0.01  # it sideslips
    assert np.max(np.abs(sixdof.trajectory.y[0, :, 11:14])) > 0.01


def test_6dof_keeps_a_unit_quaternion(crosswind_flight: SimulationResult) -> None:
    np.testing.assert_allclose(
        np.linalg.norm(crosswind_flight.trajectory.y[0, :, 7:11], axis=-1), 1.0, atol=1e-12
    )


def test_a_step_too_long_for_the_roll_damping_is_refused_with_the_fix() -> None:
    data = _data("6dof")
    data["rocket"]["rigid_body"] = {**TEST_RIGID_BODY, "c_lp": -400.0}
    with pytest.raises(ModelError, match=r"integration\.max_step to at most"):
        _run(data, 10.0)


# -- a bare rigid body --------------------------------------------------------------------------

NORMAL = np.array([0.0, 1.0, 0.0])
FULL_MASS = 5.5
DOWN = np.array([[0.0, 0.0, 1.0]])
UP = np.array([[0.0, 0.0, -1.0]])


def _body(
    *,
    reference_area: float = 0.0,
    c_lp: float = -0.5,
    misalignment_deg: float = 0.0,
    azimuth_deg: float = 0.0,
) -> RigidBodyModels:
    """A body of the inertia `diag(0.011, 1.52, 1.22)` kg m^2 at full mass, CG 1.05 m aft of the
    nose, CP at 1.4 m. With `reference_area = 0` the air does nothing to it."""
    return RigidBodyModels(
        mass=MassProperties(
            MassPropertiesConfig(
                dry_mass_kg=5.0,
                dry_cg_m=1.0,
                dry_inertia=PrincipalMoments(roll=0.01, pitch=1.5, yaw=1.2),
                propellant_mass_kg=0.5,
                propellant_station_m=1.5,
                propellant_inertia=PrincipalMoments(roll=0.001, pitch=0.02, yaw=0.02),
            )
        ),
        lifting=TableLiftingAero(
            NormalForceTable(mach=(0.0, 3.0), c_n_alpha=(12.0, 12.0), x_cp_m=(1.4, 1.4))
        ),
        axial=BodyDragAxial(np.zeros_like),
        reference_area=reference_area,
        reference_diameter=0.16,
        c_lp=c_lp,
        c_mq=-25.0,
        thrust_geometry=ThrustGeometry(
            nozzle_station=2.0,
            misalignment=math.radians(misalignment_deg),
            azimuth=math.radians(azimuth_deg),
        ),
        mass_flow_rate=lambda t: 0.0,  # the mass (and the inertia) stay at full mass
        jet_damping=False,
    )


def _inertia(rigid: RigidBodyModels) -> np.ndarray:
    return rigid.mass.at(np.array([FULL_MASS]))[1][0]


def _start(axis: np.ndarray, omega: tuple[float, float, float] = (0, 0, 0), speed: float = 0.0):
    """One member at 10 km height, the rocket axis along `axis` (a row), body rate `omega`, moving
    along the axis at `speed`."""
    y = np.zeros((1, 14))
    y[0, 2] = -10_000.0
    y[0, 3:6] = speed * axis[0]
    y[0, 6] = FULL_MASS
    y[0, 7:11] = rail_attitude(axis, NORMAL)[0]
    y[0, 11:14] = omega
    return y


def _fly(
    rigid: RigidBodyModels,
    y0: np.ndarray,
    duration: float,
    *,
    thrust: float = 0.0,
    gravity: float = 0.0,
    step: float = 0.005,
) -> SimulationResult:
    """`run_flight` of a 6DOF body in a constant-density air, free from the start."""
    atmosphere = ConstantAtmosphere(ConstantAtmosphereConfig(density_kg_m3=1.225))
    return run_flight(
        LaunchFrame(earth="flat", latitude=39.0, elevation=0.0),
        y0,
        make_step_grid(0.0, duration, max_step=step),
        rail_direction=UP,
        rail_length=None,
        gravity=FlatGravity(gravity),
        thrust=lambda t: thrust,
        drag=lambda t, h, v: np.zeros_like(v),
        mass_flow_rate=lambda t: 0.0,
        atmosphere=atmosphere,
        dynamics=SixDof(rigid, NORMAL, actuator_columns=max(0, y0.shape[1] - 14)),
    )


def test_a_torque_free_body_conserves_angular_momentum_and_energy() -> None:
    rigid = _body()
    inertia = _inertia(rigid)
    result = _fly(rigid, _start(DOWN, omega=(3.0, 0.5, -0.4)), 3.0, step=0.005)
    y = result.trajectory.y[0]
    omega = y[:, 11:14]
    momentum_ned = np.einsum("kij,kj->ki", rotation_matrix(y[:, 7:11]), omega @ inertia.T)
    energy = 0.5 * np.einsum("ki,ij,kj->k", omega, inertia, omega)
    np.testing.assert_allclose(momentum_ned, np.full_like(momentum_ned, momentum_ned[0]), atol=1e-8)
    np.testing.assert_allclose(energy, np.full_like(energy, energy[0]), rtol=1e-8)
    assert np.ptp(omega[:, 0]) > 0.1  # the body did tumble: the test is not trivially passing


def test_a_symmetric_spinning_body_precesses_at_the_analytic_rate() -> None:
    """`I_yy = I_zz = I_t`, spin `p`, a small transverse rate: the transverse rate rotates at
    `(I_x - I_t) p / I_t` about the axis (body frame). Here a dry body with equal pitch/yaw."""
    rigid = replace(_body(), mass=_symmetric_mass())
    inertia = _inertia(rigid)
    spin = 20.0
    result = _fly(rigid, _start(DOWN, omega=(spin, 0.05, 0.0)), 2.0, step=0.002)
    omega = result.trajectory.y[0, :, 11:14]
    rate = (inertia[0, 0] - inertia[1, 1]) * spin / inertia[1, 1]
    phase = np.unwrap(np.arctan2(omega[:, 2], omega[:, 1]))
    t = result.trajectory.t
    assert (phase[-1] - phase[0]) / (t[-1] - t[0]) == pytest.approx(rate, rel=1e-4)
    np.testing.assert_allclose(omega[:, 0], spin, rtol=1e-9)  # the spin is a constant of motion


def _symmetric_mass() -> MassProperties:
    return MassProperties(
        MassPropertiesConfig(
            dry_mass_kg=5.0,
            dry_cg_m=1.0,
            dry_inertia=PrincipalMoments(roll=0.01, pitch=1.5, yaw=1.5),
            propellant_mass_kg=0.5,
            propellant_station_m=1.5,
            propellant_inertia=PrincipalMoments(roll=0.001, pitch=0.02, yaw=0.02),
        )
    )


def test_roll_damping_decays_the_roll_rate_with_the_analytic_time_constant() -> None:
    """At constant speed `V` along the axis (no thrust, drag or gravity), the roll rate obeys
    `I_x dp/dt = q S d (d / 2V) C_lp p`: `p = p0 exp(-t / tau)`,
    `1/tau = rho V S d^2 |C_lp| / (4 I_x)`."""
    rigid = _body(reference_area=0.02, c_lp=-0.5)
    speed, p0 = 100.0, 2.0
    result = _fly(rigid, _start(UP, omega=(p0, 0.0, 0.0), speed=speed), 3.0, step=0.01)
    decay = 1.225 * speed * 0.02 * 0.16**2 * 0.5 / (4.0 * _inertia(rigid)[0, 0])
    t = result.trajectory.t
    roll = result.trajectory.y[0, :, 11]
    np.testing.assert_allclose(roll, p0 * np.exp(-decay * t), rtol=1e-6)
    np.testing.assert_allclose(result.trajectory.y[0, :, 12:14], 0.0, atol=1e-12)


@pytest.mark.parametrize("azimuth_deg", [0.0, 90.0])  # towards body +y, towards body +z
def test_a_thrust_misalignment_turns_and_pushes_the_body_the_expected_way(
    azimuth_deg: float,
) -> None:
    """Thrust tilted by `e` towards body +y (azimuth 0) from a nozzle aft of the CG pushes the tail
    to +y: the nose goes to -y (`omega_z < 0`) and the rocket gains speed along +y. The angular
    acceleration at the start is `(x_cg - x_n) T sin(e) / I_zz`."""
    rigid = _body(misalignment_deg=2.0, azimuth_deg=azimuth_deg)
    thrust, duration = 100.0, 0.05
    result = _fly(rigid, _start(UP), duration, thrust=thrust, gravity=0.0)
    omega, velocity = result.trajectory.y[0, -1, 11:14], result.trajectory.y[0, -1, 3:6]
    x_cg = rigid.mass.at(np.array([FULL_MASS]))[0][0]
    arm = x_cg - 2.0
    inertia = _inertia(rigid)
    force = thrust * math.sin(math.radians(2.0))
    if azimuth_deg == 0.0:
        expected = arm * force / inertia[2, 2] * duration  # about z_b
        assert omega[2] == pytest.approx(expected, rel=1e-2)
        assert omega[2] < 0.0 and velocity[1] > 0.0  # y_b is East
    else:
        expected = -arm * force / inertia[1, 1] * duration  # about y_b
        assert omega[1] == pytest.approx(expected, rel=1e-2)
        assert omega[1] > 0.0 and velocity[0] > 0.0  # z_b is North
    assert abs(omega[0]) < 1e-12


def test_a_wheel_gains_the_momentum_the_body_loses() -> None:
    """One wheel on the roll axis, commanded to give the body a torque `T` from rest: the body
    rate is `T t / I_x`, the wheel's momentum `-T t`, so the sum stays zero."""
    wheels = ReactionWheels([Wheel(inertia=0.002, max_torque=0.05, max_speed=2000.0)])
    wheels.command(0.0, np.array([0.01, 0.0, 0.0]))
    rigid = attach_actuator(_body(), "wheels", wheels, n_states=1)
    y0 = np.hstack([_start(DOWN), [[0.0]]])  # wheel momentum h = J (Omega0 + omega) = 0
    result = _fly(rigid, y0, 2.0)
    y = result.trajectory.y[0]
    t = result.trajectory.t
    inertia = _inertia(rigid)
    np.testing.assert_allclose(y[:, 11], 0.01 * t / inertia[0, 0], rtol=1e-9, atol=1e-12)
    np.testing.assert_allclose(y[:, 14], -0.01 * t, rtol=1e-9, atol=1e-12)
    np.testing.assert_allclose(inertia[0, 0] * y[:, 11] + y[:, 14], 0.0, atol=1e-12)
    assert y[-1, 11] > 0.0 > y[-1, 14]  # equal and opposite


def test_three_wheels_exchange_momentum_with_a_tumbling_body_without_changing_the_total() -> None:
    wheels = ReactionWheels(
        [
            Wheel(inertia=0.002, max_torque=0.05, max_speed=2000.0, axis=axis)
            for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1))
        ]
    )
    wheels.command(0.0, np.array([0.01, -0.02, 0.03]))
    rigid = attach_actuator(_body(), "wheels", wheels, n_states=3)
    omega0 = (0.5, 0.2, -0.1)
    wheel_momentum = 0.002 * np.array([omega0])  # h = J (Omega0 + omega) with the wheels at rest
    y0 = np.hstack([_start(DOWN, omega=omega0), wheel_momentum])
    result = _fly(rigid, y0, 2.0, step=0.005)
    y = result.trajectory.y[0]
    inertia = _inertia(rigid)
    total_body = y[:, 11:14] @ inertia.T + y[:, 14:17]  # I_b omega + A h, A = identity here
    total_ned = np.einsum("kij,kj->ki", rotation_matrix(y[:, 7:11]), total_body)
    np.testing.assert_allclose(total_ned, np.full_like(total_ned, total_ned[0]), atol=1e-8)
    assert np.max(np.abs(y[:, 14:17])) > 0.01  # the wheels did take momentum
