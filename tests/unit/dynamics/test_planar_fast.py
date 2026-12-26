"""The dedicated planar right-hand side (`dynamics/planar_body.py`) against the plane-locked 6DOF
one it replaces (`Planar(..., reference=True)`): same derivatives to round-off, one member (Python
floats) and many (numpy), with wind across the plane, actuators and extra forces; a state outside
the plane's family goes through the reference; the step-size limits and the mass shortcut agree."""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest
from flight_helpers import FlatGravity

from rocket_physics.actuators.interface import Loads
from rocket_physics.dynamics.attitude import quat_from_matrix
from rocket_physics.dynamics.forces import drag_force
from rocket_physics.dynamics.loads import (
    BodyContext,
    BodyDragAxial,
    RigidBodyModels,
    ThrustGeometry,
)
from rocket_physics.dynamics.models import Planar
from rocket_physics.dynamics.planar_body import PlaneFrame, fast_hold_in_plane, pitch_trig
from rocket_physics.dynamics.rail import rail_plane_normal
from rocket_physics.dynamics.rigid_body import hold_in_plane
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.dynamics.translational import ForceSources
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.lifting import NormalForceTable, TableLiftingAero
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.mass.properties import (
    MassProperties,
    MassPropertiesConfig,
    PrincipalMoments,
)
from rocket_physics.types.frames import LaunchFrame

S_REF, D_REF = 0.02, 0.16


def _cd(mach: np.ndarray) -> np.ndarray:
    return 0.3 + 0.1 * mach


def _models(**overrides: object) -> RigidBodyModels:
    """TEST-ONLY rigid body numbers (the same as `test_loads.py`)."""
    mass = MassProperties(
        MassPropertiesConfig(
            dry_mass_kg=5.0,
            dry_cg_m=1.0,
            dry_inertia=PrincipalMoments(roll=0.01, pitch=1.5, yaw=1.5),
            propellant_mass_kg=0.5,
            propellant_station_m=1.5,
            propellant_inertia=PrincipalMoments(roll=0.001, pitch=0.02, yaw=0.02),
        )
    )
    fields: dict[str, object] = {
        "mass": mass,
        "lifting": TableLiftingAero(
            NormalForceTable(mach=(0.0, 3.0), c_n_alpha=(12.0, 12.0), x_cp_m=(1.4, 1.4))
        ),
        "axial": BodyDragAxial(_cd),
        "reference_area": S_REF,
        "reference_diameter": D_REF,
        "c_lp": -0.5,
        "c_mq": -25.0,
        "thrust_geometry": ThrustGeometry(
            nozzle_station=2.0, offset_z=0.003, misalignment=0.01, azimuth=0.4
        ),
        "mass_flow_rate": lambda t: 0.2,
    }
    fields.update(overrides)
    return RigidBodyModels(**fields)  # type: ignore[arg-type]


def _sources(**overrides: object) -> ForceSources:
    def drag_in_air(state, speed):  # type: ignore[no-untyped-def]
        return drag_force(
            density=state.density,
            speed=speed,
            reference_area=S_REF,
            drag_coefficient=_cd(speed / state.speed_of_sound),
        )

    fields: dict[str, object] = {
        "surroundings": Surroundings(
            LaunchFrame(earth="flat", latitude=39.0, elevation=0.0), FlatGravity()
        ),
        "thrust": lambda t: 100.0,
        "drag": lambda t, h, v: 0.0,
        "atmosphere": Isa(IsaConfig()),
        "drag_in_air": drag_in_air,
    }
    fields.update(overrides)
    return ForceSources(**fields)  # type: ignore[arg-type]


NORMAL = rail_plane_normal(33.0)
E_H = np.array([NORMAL[1], -NORMAL[0], 0.0])
DOWN = np.array([0.0, 0.0, 1.0])
RTOL = 1e-11


def _wind(t, pos):  # type: ignore[no-untyped-def]
    """A shear with a part across the plane (the plane lock must drop it)."""
    height = -pos[:, 2:3]
    return np.array([[3.0, -4.0, 0.0]]) * (1.0 + 0.001 * height)


def _world(**overrides: object) -> ForceSources:
    base = _sources(**overrides)
    surroundings = Surroundings(
        LaunchFrame(earth="flat", latitude=39.0, elevation=0.0), FlatGravity(), _wind
    )
    return ForceSources(
        surroundings,
        base.thrust,
        base.drag,
        atmosphere=base.atmosphere,
        drag_in_air=base.drag_in_air,
        extra_forces=base.extra_forces,
    )


def _states(pitches: list[float], *, scale: float = 1.0) -> np.ndarray:
    """Planar states at the given pitch angles: velocity in the plane, a body rate about y."""
    rows = []
    for k, pitch in enumerate(pitches):
        x_b = np.cos(pitch) * E_H - np.sin(pitch) * DOWN
        z_b = np.sin(pitch) * E_H + np.cos(pitch) * DOWN
        quat = quat_from_matrix(np.stack([x_b, NORMAL, z_b], axis=-1))
        vel = 40.0 * (1 + k) * (0.3 * E_H - 0.9 * DOWN)
        row = np.zeros(14)
        row[0:3] = (10.0 * k, -5.0 * k, -300.0 - 100.0 * k)
        row[3:6] = vel
        row[6] = 5.1 + 0.1 * k
        row[7:11] = quat * scale  # a stage's quaternion is not unit length
        row[12] = 0.2 - 0.1 * k
        rows.append(row)
    return np.array(rows)


def _both(rigid, sources, y, t=0.7):  # type: ignore[no-untyped-def]
    args = (sources, lambda time: 0.2, np.zeros((len(y), 3)), None)
    fast = Planar(rigid, NORMAL).free_rhs(*args)(t, y, 0)
    slow = Planar(rigid, NORMAL, reference=True).free_rhs(*args)(t, y, 0)
    return fast, slow


def _close(fast: np.ndarray, slow: np.ndarray) -> None:
    scale = np.maximum(np.abs(slow).max(axis=0), 1e-12)
    assert (np.abs(fast - slow) / scale).max() < RTOL


def test_one_member_matches_the_reference_derivatives() -> None:
    for pitch in (0.2, 1.1, -0.4, 2.5):
        _close(*_both(_models(), _world(), _states([pitch])))


def test_many_members_match_the_reference_derivatives() -> None:
    _close(*_both(_models(), _world(), _states([0.3, 1.2, -0.7, 2.9])))


def test_a_stage_quaternion_that_is_not_unit_length_matches_too() -> None:
    _close(*_both(_models(), _world(), _states([0.4, 0.9], scale=1.013)))
    _close(*_both(_models(), _world(), _states([0.4], scale=0.987)))


def test_an_unsteady_burn_and_no_jet_damping_match() -> None:
    rigid = _models(jet_damping=False, mass_flow_rate=lambda t: 0.5 + 0.1 * t)
    _close(*_both(rigid, _world(), _states([0.6, 1.0])))


def test_the_wind_across_the_plane_is_dropped_in_both() -> None:
    fast, slow = _both(_models(), _world(), _states([0.5]))
    assert abs(fast[0, 3:6] @ NORMAL) < 1e-12
    _close(fast, slow)


def test_actuators_and_extra_forces_match_and_the_out_of_plane_part_is_dropped() -> None:
    seen: list[BodyContext] = []

    def actuator(context: BodyContext) -> Loads:
        seen.append(context)
        n = context.mass.shape[0]
        force = np.tile([1.5, -2.0, 3.0], (n, 1))
        moment = np.tile([0.4, -0.7, 0.9], (n, 1)) * context.flow.alpha_t[:, np.newaxis]
        return Loads(force=force, moment=moment)

    def extra(t, step, pos, vel, mass, air):  # type: ignore[no-untyped-def]
        return np.tile([0.5, 0.25, -1.0], (len(mass), 1))

    rigid = _models(actuators={"fins": actuator})
    sources = _world(extra_forces=(extra,))
    y = _states([0.7, 1.3])
    _close(*_both(rigid, sources, y))
    _close(*_both(rigid, sources, y[:1]))
    assert seen


def test_a_state_off_the_plane_goes_through_the_reference_unchanged() -> None:
    y = _states([0.5])
    y[0, 7:11] = quat_from_matrix(np.eye(3))  # y_b is East, not the plane normal
    fast, slow = _both(_models(), _world(), y)
    np.testing.assert_array_equal(fast, slow)
    out = _states([0.5])
    out[0, 3:6] += 7.0 * NORMAL  # a velocity across the plane
    fast, slow = _both(_models(), _world(), out)
    np.testing.assert_array_equal(fast, slow)


def test_a_normal_that_is_not_horizontal_uses_the_reference() -> None:
    tilted = np.array([0.0, 0.6, 0.8])
    assert not PlaneFrame(tilted).valid
    y = _states([0.5])
    args = (_world(), lambda time: 0.2, np.zeros((1, 3)), None)
    fast = Planar(_models(), tilted).free_rhs(*args)(0.7, y, 0)
    slow = Planar(_models(), tilted, reference=True).free_rhs(*args)(0.7, y, 0)
    np.testing.assert_array_equal(fast, slow)


def test_pitch_trig_recovers_the_angle_whatever_the_quaternion_length() -> None:
    frame = PlaneFrame(NORMAL)
    pitches = np.array([-3.0, -1.0, 0.0, 0.8, 2.0, 3.1])
    for scale in (1.0, 1.2):
        coordinates = frame.coordinates(_states(list(pitches), scale=scale)[:, 7:11])
        cos_t, sin_t = pitch_trig(coordinates)
        np.testing.assert_allclose(np.arctan2(sin_t, cos_t), pitches, atol=1e-13)


def test_holding_the_plane_agrees_with_the_reference_and_falls_back_off_the_family() -> None:
    frame = PlaneFrame(NORMAL)
    y = _states([0.3, 1.9, -2.2], scale=1.02)
    y[:, 11] = 0.3
    y[:, 13] = -0.2
    np.testing.assert_allclose(fast_hold_in_plane(frame, y), hold_in_plane(y, NORMAL), atol=1e-13)
    off = _states([0.3])
    off[0, 7:11] = quat_from_matrix(np.eye(3))
    np.testing.assert_array_equal(fast_hold_in_plane(frame, off), hold_in_plane(off, NORMAL))


def test_the_step_limits_are_the_references_with_the_same_message() -> None:
    y = _states([0.5])
    y[0, 3:6] *= 8.0
    sources = _world()
    for dt in (0.001, 0.5):
        outcomes = []
        for reference in (False, True):
            model = Planar(_models(), NORMAL, reference=reference)
            try:
                model.check_step(sources, 0.7, y, dt)
                outcomes.append("")
            except ModelError as error:
                outcomes.append(str(error))
        assert outcomes[0] == outcomes[1]
    assert outcomes[0] != ""  # the long step is refused


def test_the_checked_state_serves_the_first_stage_and_a_changed_state_does_not() -> None:
    calls: list[int] = []
    base = _models()
    lifting = base.lifting

    class Counting:
        def normal_slope(self, mach: np.ndarray):  # type: ignore[no-untyped-def]
            calls.append(1)
            return lifting.normal_slope(mach)

        def normal_force(self, mach: np.ndarray, alpha_t: np.ndarray):  # type: ignore[no-untyped-def]
            return lifting.normal_force(mach, alpha_t)  # the stage's own, at its angle of attack

    rigid = dataclasses.replace(base, lifting=Counting())  # type: ignore[arg-type]
    model = Planar(rigid, NORMAL)
    sources = model.world(_world())  # as the flight hands them over: the wind already in the plane
    rhs = model.free_rhs(sources, lambda time: 0.2, np.zeros((1, 3)), None)
    y = _states([0.5])
    model.check_step(sources, 0.7, y, 0.001)
    assert calls == [1]  # the step check reads the small-angle slope once
    calls.clear()
    hit = rhs(0.7, y, 0)
    assert calls == []  # the air of the check served the stage, which asks no small-angle slope
    model.check_step(sources, 0.7, y, 0.001)
    moved = y.copy()
    moved[0, 6] -= 0.01  # not the checked state: must not read the cached air and mass
    calls.clear()
    miss = rhs(0.7, moved, 0)
    assert calls == []  # a stage never reads the small-angle slope; a stale air would show below
    _, slow = _both(base, sources, y)
    _close(hit, slow)
    _, slow_moved = _both(base, sources, moved)
    _close(miss, slow_moved)


@pytest.mark.parametrize("masses", [[5.0, 5.2, 5.5, 5.7, 4.0], [5.5]])
def test_pitch_properties_are_what_at_gives(masses: list[float]) -> None:
    mass = _models().mass
    values = np.array(masses)
    x_cg, inertia = mass.at(values)
    x_fast, i_fast = mass.pitch_properties(values)
    np.testing.assert_array_equal(x_fast, x_cg)
    np.testing.assert_array_equal(i_fast, inertia[:, 1, 1])
