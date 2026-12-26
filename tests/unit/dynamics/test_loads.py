"""DE-A3: forces and moments on a rigid body (`dynamics/loads.py`). Axes are North, East, Down; a
rocket pointing up has `x_b = (0, 0, -1)`, `y_b = East`, `z_b = North`."""

from __future__ import annotations

import math

import numpy as np
import pytest
from flight_helpers import FlatGravity

from rocket_physics.actuators.interface import Loads, VehicleState
from rocket_physics.actuators.rigid_body import rigid_body_loads
from rocket_physics.dynamics.attitude import quat_from_matrix
from rocket_physics.dynamics.axis import direction, norm
from rocket_physics.dynamics.forces import drag_force
from rocket_physics.dynamics.loads import (
    BodyAxes,
    BodyDragAxial,
    RigidBodyModels,
    TableAxialAero,
    ThrustGeometry,
    flow_angles,
    total_loads,
)
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.dynamics.translational import ForceSources, total_force
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.models.aerodynamics.lifting import NormalForceTable, TableLiftingAero
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.mass.properties import (
    MassProperties,
    MassPropertiesConfig,
    PrincipalMoments,
)
from rocket_physics.types.frames import LaunchFrame

S_REF = 0.02
D_REF = 0.16
DRY, PROP = 5.0, 0.5
X_CG_FULL = (DRY * 1.0 + PROP * 1.5) / (DRY + PROP)
THRUST = 100.0
#: body -> NED for a rocket pointing up: x_b = Up, y_b = East, z_b = North (columns of the matrix)
UP_AXES = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])


def _cd(mach: np.ndarray) -> np.ndarray:
    return 0.3 + 0.1 * mach


def _mass_properties() -> MassProperties:
    return MassProperties(
        MassPropertiesConfig(
            dry_mass_kg=DRY,
            dry_cg_m=1.0,
            dry_inertia=PrincipalMoments(roll=0.01, pitch=1.5, yaw=1.5),
            propellant_mass_kg=PROP,
            propellant_station_m=1.5,
            propellant_inertia=PrincipalMoments(roll=0.001, pitch=0.02, yaw=0.02),
        )
    )


def _lifting(x_cp: float = 1.4) -> TableLiftingAero:
    return TableLiftingAero(
        NormalForceTable(mach=(0.0, 3.0), c_n_alpha=(12.0, 12.0), x_cp_m=(x_cp, x_cp))
    )


def _models(**overrides: object) -> RigidBodyModels:
    fields: dict[str, object] = {
        "mass": _mass_properties(),
        "lifting": _lifting(),
        "axial": BodyDragAxial(_cd),
        "reference_area": S_REF,
        "reference_diameter": D_REF,
        "c_lp": -0.5,
        "c_mq": -25.0,
        "thrust_geometry": ThrustGeometry(nozzle_station=2.0),
        "mass_flow_rate": lambda t: 0.2,
    }
    fields.update(overrides)
    return RigidBodyModels(**fields)  # type: ignore[arg-type]


def _sources(**overrides: object) -> ForceSources:
    atmosphere = Isa(IsaConfig())

    def drag_in_air(state, speed):  # type: ignore[no-untyped-def]
        mach = speed / state.speed_of_sound
        return drag_force(
            density=state.density, speed=speed, reference_area=S_REF, drag_coefficient=_cd(mach)
        )

    fields: dict[str, object] = {
        "surroundings": Surroundings(
            LaunchFrame(earth="flat", latitude=39.0, elevation=0.0), FlatGravity()
        ),
        "thrust": lambda t: THRUST,
        "drag": lambda t, h, v: 0.0,
        "atmosphere": atmosphere,
        "drag_in_air": drag_in_air,
    }
    fields.update(overrides)
    return ForceSources(**fields)  # type: ignore[arg-type]


def _state(
    vel: tuple[float, float, float],
    *,
    axes: np.ndarray = UP_AXES,
    omega: tuple[float, float, float] = (0.0, 0.0, 0.0),
    mass: float = DRY + PROP,
) -> tuple[np.ndarray, BodyAxes]:
    y = np.zeros((1, 14))
    y[0, 0:3] = (0.0, 0.0, -1000.0)
    y[0, 3:6] = vel
    y[0, 6] = mass
    y[0, 7:11] = quat_from_matrix(axes)
    y[0, 11:14] = omega
    return y, BodyAxes(axes[np.newaxis])


def _loads(vel, *, rigid=None, sources=None, **state_kwargs):  # type: ignore[no-untyped-def]
    y, axes = _state(vel, **state_kwargs)
    return total_loads(sources or _sources(), rigid or _models(), 0.0, 0, y, axes), y


# -- flow angles --------------------------------------------------------------------------------


def test_flow_angles_of_a_velocity_with_components_in_all_axes() -> None:
    u, v, w = 100.0, 6.0, 8.0
    angles = flow_angles(np.array([[u, v, w]]))
    speed = math.sqrt(u * u + v * v + w * w)
    assert angles.alpha[0] == pytest.approx(math.atan2(w, u))
    assert angles.beta[0] == pytest.approx(math.asin(v / speed))
    assert angles.alpha_t[0] == pytest.approx(math.atan2(10.0, u))
    assert angles.phi[0] == pytest.approx(math.atan2(v, w))


def test_flow_angles_are_zero_along_the_axis_and_at_rest() -> None:
    angles = flow_angles(np.array([[50.0, 0.0, 0.0], [0.0, 0.0, 0.0], [1e-9, 1e-9, 0.0]]))
    for field in (angles.alpha, angles.beta, angles.alpha_t, angles.phi):
        np.testing.assert_array_equal(field, 0.0)


def test_total_angle_of_attack_is_not_negative_and_reaches_ninety_degrees_across() -> None:
    angles = flow_angles(np.array([[0.0, 0.0, -30.0], [0.0, 30.0, 0.0], [-10.0, 0.0, 0.0]]))
    assert angles.alpha_t[0] == pytest.approx(math.pi / 2)
    assert angles.alpha_t[1] == pytest.approx(math.pi / 2)
    assert angles.alpha_t[2] == pytest.approx(math.pi)  # flying tail first


# -- the point mass is the limit ----------------------------------------------------------------


def test_with_the_axis_along_the_wind_the_force_equals_the_point_mass_force_exactly() -> None:
    sources = _sources()
    y, axes = _state((0.0, 0.0, -250.0))  # climbing straight up, nose first
    breakdown = total_loads(sources, _models(), 0.0, 0, y, axes)
    point = total_force(
        sources,
        0.0,
        0,
        y[:, 0:3],
        y[:, 3:6],
        y[:, 6],
        axis_from=lambda v_hat: v_hat,
    )
    np.testing.assert_array_equal(breakdown.force_ned, point)
    np.testing.assert_array_equal(breakdown.terms["normal"].force, 0.0)
    np.testing.assert_array_equal(breakdown.moment_body, 0.0)


def test_a_tilted_axis_along_a_slanted_wind_matches_the_point_mass_force() -> None:
    v_hat = np.array([0.6, 0.0, -0.8])
    x_b = v_hat
    y_b = np.array([0.0, 1.0, 0.0])
    z_b = np.cross(x_b, y_b)
    axes_matrix = np.stack([x_b, y_b, z_b], axis=1)
    sources = _sources()
    y, axes = _state(tuple(180.0 * v_hat), axes=axes_matrix)
    breakdown = total_loads(sources, _models(), 0.0, 0, y, axes)
    point = total_force(
        sources, 0.0, 0, y[:, 0:3], y[:, 3:6], y[:, 6], axis_from=lambda v: direction(v, norm(v))
    )
    np.testing.assert_allclose(breakdown.force_ned, point, rtol=1e-12)
    np.testing.assert_allclose(breakdown.moment_body, 0.0, atol=1e-9)


# -- signs and magnitudes -----------------------------------------------------------------------


def test_cp_aft_of_cg_gives_a_restoring_moment_that_turns_the_nose_into_the_wind() -> None:
    # Rising at 200 m/s with a 20 m/s wind component from the North seen by the rocket:
    # v_rel body = (200, 0, +20) -> alpha > 0, so the nose must pitch down (M_y < 0).
    breakdown, y = _loads((20.0, 0.0, -200.0))
    flow = flow_angles(np.array([[200.0, 0.0, 20.0]]))
    assert flow.alpha[0] > 0.0
    moment = breakdown.terms["normal"].moment[0]
    assert moment[1] < 0.0
    assert moment[0] == 0.0 and moment[2] == pytest.approx(0.0, abs=1e-12)
    # magnitude: |M_y| = q S C_Na alpha_t * (x_cp - x_cg)
    rho = Isa(IsaConfig()).state(np.array([1000.0])).density[0]
    speed = math.sqrt(200.0**2 + 20.0**2)
    normal = 0.5 * rho * speed**2 * S_REF * 12.0 * flow.alpha_t[0]
    assert moment[1] == pytest.approx(-normal * (1.4 - X_CG_FULL), rel=1e-9)


def test_the_normal_force_opposes_the_crossflow() -> None:
    breakdown, _ = _loads((20.0, 0.0, -200.0))
    assert breakdown.terms["normal"].force[0, 0] < 0.0  # the wind goes North across the rocket


def test_cp_forward_of_cg_gives_a_destabilising_moment() -> None:
    breakdown, _ = _loads((20.0, 0.0, -200.0), rigid=_models(lifting=_lifting(x_cp=0.8)))
    assert breakdown.terms["normal"].moment[0, 1] > 0.0


def test_the_sideslip_crossflow_gives_a_yaw_moment_that_is_restoring_too() -> None:
    # moving East through the air: v_rel body = (200, +20, 0); the nose must yaw towards +y_b
    breakdown, _ = _loads((0.0, 20.0, -200.0))
    moment = breakdown.terms["normal"].moment[0]
    assert moment[2] > 0.0
    assert moment[1] == pytest.approx(0.0, abs=1e-12)


@pytest.mark.parametrize(("axis", "coefficient"), [(0, -0.5), (1, -25.0), (2, -25.0)])
def test_damping_opposes_the_body_rate_with_the_formula_magnitude(
    axis: int, coefficient: float
) -> None:
    omega = [0.0, 0.0, 0.0]
    omega[axis] = 2.0
    breakdown, _ = _loads((0.0, 0.0, -100.0), omega=tuple(omega))
    moment = breakdown.terms["damping"].moment[0]
    rho = Isa(IsaConfig()).state(np.array([1000.0])).density[0]
    expected = 0.5 * rho * 100.0**2 * S_REF * D_REF * (D_REF / 200.0) * coefficient * 2.0
    assert moment[axis] == pytest.approx(expected, rel=1e-9)
    assert moment[axis] * omega[axis] < 0.0
    assert np.count_nonzero(moment) == 1


def test_roll_forcing_is_a_roll_moment_only() -> None:
    breakdown, _ = _loads((0.0, 0.0, -100.0), rigid=_models(c_l0=0.01))
    moment = breakdown.terms["roll"].moment[0]
    rho = Isa(IsaConfig()).state(np.array([1000.0])).density[0]
    assert moment[0] == pytest.approx(0.5 * rho * 100.0**2 * S_REF * D_REF * 0.01)
    assert moment[1] == moment[2] == 0.0


def test_jet_damping_opposes_pitch_and_yaw_rates_and_not_roll() -> None:
    breakdown, _ = _loads((0.0, 0.0, -100.0), omega=(3.0, 1.0, -2.0))
    moment = breakdown.terms["jet"].moment[0]
    arm_squared = (2.0 - X_CG_FULL) ** 2
    assert moment[0] == 0.0
    assert moment[1] == pytest.approx(-0.2 * arm_squared * 1.0)
    assert moment[2] == pytest.approx(-0.2 * arm_squared * -2.0)


def test_jet_damping_can_be_switched_off() -> None:
    breakdown, _ = _loads(
        (0.0, 0.0, -100.0), omega=(0.0, 1.0, 0.0), rigid=_models(jet_damping=False)
    )
    np.testing.assert_array_equal(breakdown.terms["jet"].moment, 0.0)


def test_a_misaligned_thrust_makes_a_yaw_moment_about_the_cg() -> None:
    epsilon = math.radians(1.0)
    geometry = ThrustGeometry(nozzle_station=2.0, misalignment=epsilon, azimuth=0.0)
    breakdown, _ = _loads((0.0, 0.0, -100.0), rigid=_models(thrust_geometry=geometry))
    thrust = breakdown.terms["thrust"]
    # F_b = T (cos e, sin e, 0); r_n = (x_cg - x_n, 0, 0); M_z = r_x F_y < 0
    assert thrust.moment[0, 2] == pytest.approx((X_CG_FULL - 2.0) * THRUST * math.sin(epsilon))
    assert thrust.moment[0, 0] == thrust.moment[0, 1] == 0.0
    assert norm(thrust.force)[0] == pytest.approx(THRUST)


def test_an_aligned_thrust_through_the_axis_makes_no_moment() -> None:
    breakdown, _ = _loads((0.0, 0.0, -100.0))
    np.testing.assert_array_equal(breakdown.terms["thrust"].moment, 0.0)


# -- the breakdown ------------------------------------------------------------------------------


def test_the_total_is_the_sum_of_the_terms_and_the_weight_is_in_it() -> None:
    breakdown, y = _loads((20.0, 0.0, -200.0), omega=(0.5, 0.2, 0.1))
    assert set(breakdown.terms) >= {"thrust", "axial", "normal", "damping", "roll", "jet", "weight"}
    np.testing.assert_allclose(
        breakdown.force_ned, sum(term.force for term in breakdown.terms.values())
    )
    np.testing.assert_allclose(
        breakdown.moment_body, sum(term.moment for term in breakdown.terms.values())
    )
    np.testing.assert_allclose(breakdown.terms["weight"].force, [[0.0, 0.0, 5.5 * 9.80665]])


def test_the_breakdown_gives_the_inertia_and_cg_of_the_mass_state() -> None:
    breakdown, _ = _loads((0.0, 0.0, -100.0), mass=DRY)  # burnt out
    assert breakdown.x_cg[0] == pytest.approx(1.0)
    assert breakdown.inertia[0] == pytest.approx(np.diag([0.01, 1.5, 1.5]))


def test_extra_forces_act_at_the_cg_without_a_moment() -> None:
    def push(t, step, pos, vel, mass, air):  # type: ignore[no-untyped-def]
        return np.array([[1.0, 2.0, 3.0]])

    breakdown, _ = _loads((0.0, 0.0, -100.0), sources=_sources(extra_forces=(push,)))
    np.testing.assert_array_equal(breakdown.terms["extra"].force, [[1.0, 2.0, 3.0]])
    np.testing.assert_array_equal(breakdown.terms["extra"].moment, 0.0)


def test_an_open_canopy_adds_its_drag_without_a_moment() -> None:
    sources = _sources()
    y, axes = _state((0.0, 0.0, 30.0), mass=DRY)
    breakdown = total_loads(sources, _models(), 0.0, 0, y, axes, np.array([0.5]))
    assert breakdown.terms["chute"].force[0, 2] < 0.0  # falling: the canopy pulls up
    np.testing.assert_array_equal(breakdown.terms["chute"].moment, 0.0)


def test_at_rest_in_the_air_there_are_no_aerodynamic_loads_and_nothing_is_nan() -> None:
    breakdown, _ = _loads((0.0, 0.0, 0.0), omega=(0.0, 1.0, 0.0))
    assert np.all(np.isfinite(breakdown.force_ned)) and np.all(np.isfinite(breakdown.moment_body))
    for name in ("axial", "normal", "damping"):
        np.testing.assert_array_equal(breakdown.terms[name].force, 0.0)
        np.testing.assert_array_equal(breakdown.terms[name].moment, 0.0)


def test_several_members_are_evaluated_independently() -> None:
    y, axes = _state((20.0, 0.0, -200.0))
    y2 = np.vstack([y, y])
    y2[1, 3:6] = (0.0, 0.0, -200.0)  # the second one has no crossflow
    both = BodyAxes(np.repeat(axes.R, 2, axis=0))
    breakdown = total_loads(_sources(), _models(), 0.0, 0, y2, both)
    assert breakdown.terms["normal"].moment[0, 1] < 0.0
    assert breakdown.terms["normal"].moment[1, 1] == pytest.approx(0.0, abs=1e-12)


def test_a_rigid_body_without_an_atmosphere_is_a_model_error() -> None:
    y, axes = _state((0.0, 0.0, -100.0))
    with pytest.raises(ModelError, match="atmosphere"):
        total_loads(_sources(atmosphere=None), _models(), 0.0, 0, y, axes)


# -- the axial coefficient seam -----------------------------------------------------------------


def test_the_default_axial_coefficient_is_the_drag_at_zero_angle_of_attack() -> None:
    axial = BodyDragAxial(_cd)
    mach = np.array([0.5, 0.5])
    np.testing.assert_array_equal(axial(mach, np.array([0.0, 0.2])), _cd(mach))


def _table() -> TableAxialAero:
    return TableAxialAero(mach=[0.0, 1.0], alpha=[0.0, 0.2], c_a=[[0.30, 0.50], [0.40, 0.80]])


def test_the_axial_table_is_bilinear_and_exact_at_its_points() -> None:
    table = _table()
    np.testing.assert_allclose(table(np.array([0.0, 1.0]), np.array([0.2, 0.0])), [0.50, 0.40])
    np.testing.assert_allclose(table(np.array([0.5]), np.array([0.1])), [0.5])  # mean of 4 corners


def test_asking_outside_the_axial_table_is_a_model_error() -> None:
    with pytest.raises(ModelError, match="Mach"):
        _table()(np.array([1.5]), np.array([0.0]))
    with pytest.raises(ModelError, match="alpha"):
        _table()(np.array([0.5]), np.array([0.3]))


def test_a_malformed_axial_table_is_a_config_error() -> None:
    with pytest.raises(ConfigError, match="shape"):
        TableAxialAero(mach=[0.0, 1.0], alpha=[0.0, 0.2], c_a=[[0.3, 0.5]])
    with pytest.raises(ConfigError, match="increasing"):
        TableAxialAero(mach=[1.0, 0.0], alpha=[0.0, 0.2], c_a=[[0.3, 0.5], [0.3, 0.5]])


def test_a_user_axial_table_overrides_the_default_and_grows_the_drag_with_the_angle() -> None:
    table = TableAxialAero(mach=[0.0, 1.0], alpha=[0.0, 0.5], c_a=[[0.3, 0.9], [0.3, 0.9]])
    aligned, _ = _loads((0.0, 0.0, -200.0), rigid=_models(axial=table))
    tilted, _ = _loads((20.0, 0.0, -200.0), rigid=_models(axial=table))
    default_tilted, _ = _loads((20.0, 0.0, -200.0))
    assert norm(tilted.terms["axial"].force)[0] > norm(default_tilted.terms["axial"].force)[0]
    assert norm(aligned.terms["axial"].force)[0] > 0.0


# -- actuator pieces seen by the body -----------------------------------------------------------


class _Probe:
    """An actuator that records what it was told, makes a force and a moment."""

    makes_moment = True
    max_step = np.inf

    def __init__(self, state_size: int = 0) -> None:
        self.seen: VehicleState | None = None
        self.state_seen: np.ndarray | None = None
        self._state_size = state_size

    def command(self, t: float, value: object) -> None: ...
    def reset(self) -> None: ...

    def initial_state(self, vehicle: VehicleState) -> np.ndarray:
        return np.full(self._state_size, -1.0)

    def state_rate(self, vehicle: VehicleState, state: np.ndarray) -> np.ndarray:
        return np.zeros(self._state_size)

    def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads:
        self.seen, self.state_seen = vehicle, state
        n = vehicle.velocity_air.shape[0]
        return Loads(force=np.full((n, 3), 1.0), moment=np.full((n, 3), 0.5))


def test_the_rigid_body_adapter_returns_force_and_moment_with_the_attitude_filled_in() -> None:
    probe = _Probe()
    rigid = _models(actuators={"probe": rigid_body_loads(probe)})
    breakdown, y = _loads((20.0, 0.0, -200.0), rigid=rigid, omega=(0.1, 0.2, 0.3))
    np.testing.assert_array_equal(breakdown.terms["probe"].force, [[1.0, 1.0, 1.0]])
    np.testing.assert_array_equal(breakdown.terms["probe"].moment, [[0.5, 0.5, 0.5]])
    assert probe.seen is not None
    np.testing.assert_array_equal(probe.seen.attitude, y[:, 7:11])
    np.testing.assert_array_equal(probe.seen.rate, y[:, 11:14])
    assert probe.seen.alpha[0] == pytest.approx(math.atan2(20.0, 200.0))
    # the total contains the actuator's force and moment
    others = sum(t.force for name, t in breakdown.terms.items() if name != "probe")
    np.testing.assert_allclose(breakdown.force_ned, others + 1.0)


def test_an_actuator_with_a_state_reads_its_own_columns_after_omega() -> None:
    probe = _Probe(state_size=2)
    rigid = _models(actuators={"wheels": rigid_body_loads(probe, slice(1, 3))})
    y, axes = _state((0.0, 0.0, -100.0))
    y = np.hstack([y, [[9.0, 7.0, 8.0]]])  # three actuator columns; the probe owns the last two
    total_loads(_sources(), rigid, 0.0, 0, y, axes)
    np.testing.assert_array_equal(probe.state_seen, [[7.0, 8.0]])


def test_an_actuator_with_no_columns_in_the_state_starts_from_its_initial_state() -> None:
    probe = _Probe(state_size=2)
    rigid = _models(actuators={"wheels": rigid_body_loads(probe)})
    _loads((0.0, 0.0, -100.0), rigid=rigid)
    np.testing.assert_array_equal(probe.state_seen, [-1.0, -1.0])
