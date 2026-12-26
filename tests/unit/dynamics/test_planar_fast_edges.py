"""QA edge cases of the dedicated planar right-hand side against the plane-locked reference
(`Planar(..., reference=True)`): plane normals that do not line up with the rail azimuth, pitch
angles over the whole circle and the sign of the quaternion, zero airspeed, mass at and past the
burnout boundary, mixed canopy ensembles, a stale cache, `pitch_properties` for both inertia
inputs, and whole mid-flight starts from `reduce()`. TEST-ONLY numbers."""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest
from flight_helpers import FlatGravity

from rocket_physics.dynamics.attitude import quat_from_matrix
from rocket_physics.dynamics.forces import drag_force
from rocket_physics.dynamics.loads import BodyDragAxial, RigidBodyModels, ThrustGeometry
from rocket_physics.dynamics.models import Planar
from rocket_physics.dynamics.rail import rail_plane_normal
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.dynamics.translational import ForceSources
from rocket_physics.models.aerodynamics.lifting import NormalForceTable, TableLiftingAero
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.mass.properties import (
    GrainGeometry,
    MassProperties,
    MassPropertiesConfig,
    PrincipalMoments,
)
from rocket_physics.types.frames import LaunchFrame

S_REF, D_REF = 0.02, 0.16
RTOL = 1e-9  # the acceptance bound; the observed agreement is ~1e-13
DOWN = np.array([0.0, 0.0, 1.0])


def _mass(grain: bool = False) -> MassProperties:
    extra: dict[str, object] = (
        {"grain": GrainGeometry(outer_diameter_m=0.08, core_diameter_m=0.03, length_m=0.4)}
        if grain
        else {"propellant_inertia": PrincipalMoments(roll=0.001, pitch=0.02, yaw=0.02)}
    )
    return MassProperties(
        MassPropertiesConfig(
            dry_mass_kg=5.0,
            dry_cg_m=1.0,
            dry_inertia=PrincipalMoments(roll=0.01, pitch=1.5, yaw=1.5),
            propellant_mass_kg=0.5,
            propellant_station_m=1.5,
            **extra,  # type: ignore[arg-type]
        )
    )


def _models(grain: bool = False, **overrides: object) -> RigidBodyModels:
    fields: dict[str, object] = {
        "mass": _mass(grain),
        "lifting": TableLiftingAero(
            NormalForceTable(mach=(0.0, 3.0), c_n_alpha=(12.0, 12.0), x_cp_m=(1.4, 1.4))
        ),
        "axial": BodyDragAxial(lambda mach: 0.3 + 0.1 * mach),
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


def _world(wind: bool | str = True, thrust: float = 100.0) -> ForceSources:
    def drag_in_air(state, speed):  # type: ignore[no-untyped-def]
        return drag_force(
            density=state.density,
            speed=speed,
            reference_area=S_REF,
            drag_coefficient=0.3 + 0.1 * speed / state.speed_of_sound,
        )

    def air(t, pos):  # type: ignore[no-untyped-def]
        return np.array([[3.0, -4.0, 0.0]]) * (1.0 + 0.001 * -pos[:, 2:3])

    return ForceSources(
        Surroundings(
            LaunchFrame(earth="flat", latitude=39.0, elevation=0.0),
            FlatGravity(),
            (lambda t, pos: np.zeros_like(pos)) if wind == "zero" else (air if wind else None),
        ),
        lambda t: thrust,
        lambda t, h, v: 0.0,
        atmosphere=Isa(IsaConfig()),
        drag_in_air=drag_in_air,
    )


def _state(normal: np.ndarray, pitch: float, *, k: int = 0, flip: bool = False) -> np.ndarray:
    e_h = np.array([normal[1], -normal[0], 0.0])
    x_b = np.cos(pitch) * e_h - np.sin(pitch) * DOWN
    z_b = np.sin(pitch) * e_h + np.cos(pitch) * DOWN
    quat = quat_from_matrix(np.stack([x_b, normal, z_b], axis=-1))
    row = np.zeros(14)
    row[0:3] = (10.0 * k, -5.0 * k, -300.0 - 100.0 * k)
    row[3:6] = 60.0 * (0.4 * e_h - 0.8 * DOWN)
    row[6] = 5.3
    row[7:11] = -quat if flip else quat
    row[12] = 0.3
    return row


def _close(fast: np.ndarray, slow: np.ndarray, rtol: float = RTOL) -> None:
    # a column that is zero up to round-off (the North acceleration of an East flight) is
    # measured against the largest column, not against its own noise
    scale = np.maximum(np.abs(slow).max(axis=0), 1e-9 * np.abs(slow).max())
    assert (np.abs(fast - slow) / scale).max() < rtol


def _pair(rigid, sources, normal, y, chute=None, t=0.7):  # type: ignore[no-untyped-def]
    args = (sources, lambda time: 0.2, np.zeros((len(y), 3)), chute)
    out = []
    for reference in (False, True):
        model = Planar(rigid, normal, reference=reference)
        out.append(model.free_rhs(model.world(sources), *args[1:])(t, y, 0))
    return out


AZIMUTHS = [0.0, 33.0, 90.0, 135.0, 180.0, 217.0, 270.0, 359.0]


@pytest.mark.parametrize("azimuth", AZIMUTHS)
def test_every_plane_and_the_whole_pitch_circle_match_with_either_quaternion_sign(
    azimuth: float,
) -> None:
    normal = rail_plane_normal(azimuth)
    pitches = list(np.linspace(-np.pi, np.pi, 13)) + [np.pi - 1e-9, -np.pi + 1e-9, 3.5, -4.0]
    for flip in (False, True):
        for pitch in pitches:
            y = _state(normal, pitch, flip=flip)[np.newaxis]
            _close(*_pair(_models(), _world(), normal, y))
        many = np.stack([_state(normal, p, k=i, flip=flip) for i, p in enumerate(pitches)])
        _close(*_pair(_models(), _world(), normal, many))


def test_zero_airspeed_on_the_pad_and_at_rest_match() -> None:
    normal = rail_plane_normal(90.0)
    y = _state(normal, 1.4)[np.newaxis]
    y[0, 3:6] = 0.0
    y[0, 12] = 0.0
    for wind in (False,):
        fast, slow = _pair(_models(), _world(wind=wind), normal, y)
        assert np.isfinite(fast).all()
        _close(fast, slow)
    two = np.concatenate([y, _state(normal, 0.2, k=1)[np.newaxis]])
    fast, slow = _pair(_models(), _world(wind=False), normal, two)
    assert np.isfinite(fast).all()
    _close(fast, slow)
    # the same with a ground wind exactly cancelling a velocity (air speed 0 with ground speed != 0)
    moving = _state(normal, 1.4)[np.newaxis]
    base = _world(wind=False)
    drift = moving[0, 3:6].copy()
    still = dataclasses.replace(
        base,
        surroundings=Surroundings(
            LaunchFrame(earth="flat", latitude=39.0, elevation=0.0),
            FlatGravity(),
            lambda t, pos: np.broadcast_to(drift, pos.shape).copy(),
        ),
    )
    fast, slow = _pair(_models(), still, normal, moving)
    assert np.isfinite(fast).all()
    _close(fast, slow)


@pytest.mark.parametrize("grain", [False, True])
def test_mass_around_the_burnout_boundary_matches(grain: bool) -> None:
    normal = rail_plane_normal(77.0)
    for mass in (5.0, 5.0 - 1e-9, 5.0 + 1e-12, 5.5, 5.5 + 1e-12, 5.6, 4.0, 5.25):
        y = _state(normal, 0.9)[np.newaxis]
        y[0, 6] = mass
        _close(*_pair(_models(grain), _world(), normal, y))
        two = np.concatenate([y, y * np.array([1] * 6 + [0.999] + [1] * 7)])
        _close(*_pair(_models(grain), _world(), normal, two))


@pytest.mark.parametrize("grain", [False, True])
def test_pitch_properties_are_at_for_both_inertia_inputs(grain: bool) -> None:
    mass = _mass(grain)
    values = np.concatenate(
        [np.linspace(3.0, 6.5, 71), [5.0, 5.5, 5.0 - 1e-15, 5.5 + 1e-15], [5.2]]
    )
    x_cg, inertia = mass.at(values)
    x_fast, i_fast = mass.pitch_properties(values)
    np.testing.assert_array_equal(x_fast, x_cg)
    np.testing.assert_array_equal(i_fast, inertia[:, 1, 1])
    scalar = mass.pitch_properties(np.float64(5.2))
    np.testing.assert_array_equal(scalar[1], mass.at(np.float64(5.2))[1][1, 1])
    batch = mass.pitch_properties(values.reshape(-1, 1)[:6])
    np.testing.assert_array_equal(batch[1], mass.at(values.reshape(-1, 1)[:6])[1][..., 1, 1])


def test_a_canopy_ensemble_with_open_and_closed_members_matches() -> None:
    normal = rail_plane_normal(40.0)
    y = np.stack([_state(normal, p, k=i) for i, p in enumerate((0.3, 1.0, -2.0, 2.9))])
    for chute in (
        np.array([0.0, 1.5, 0.0, 2.0]),
        np.array([1.5, 1.5, 1.5, 1.5]),
        np.array([0.0, 0.0, 0.0, 0.0]),
        np.array([0.0, 0.0, 0.0, 1e-9]),
    ):
        _close(*_pair(_models(), _world(), normal, y, chute=chute))
    # one member, open: the vector path is taken
    for c in (np.array([1.5]), np.array([0.0])):
        _close(*_pair(_models(), _world(), normal, y[:1], chute=c))


def test_a_stale_cache_never_serves_another_state_time_or_sources() -> None:
    normal = rail_plane_normal(90.0)
    model = Planar(_models(), normal)
    ref = Planar(_models(), normal, reference=True)
    sources = model.world(_world())
    other = model.world(_world(thrust=50.0))
    args = (lambda time: 0.2, np.zeros((1, 3)), None)
    y = _state(normal, 0.8)[np.newaxis]
    rhs = model.free_rhs(sources, *args)
    rhs_other = model.free_rhs(other, *args)
    rhs_ref = ref.free_rhs(ref.world(_world()), *args)
    model.check_step(sources, 0.7, y, 0.001)
    # a different time, same state: miss
    _close(rhs(0.9, y, 0), rhs_ref(0.9, y, 0))
    model.check_step(sources, 0.7, y, 0.001)
    # other sources, same t and y
    got = rhs_other(0.7, y, 0)
    want = ref.free_rhs(ref.world(_world(thrust=50.0)), *args)(0.7, y, 0)
    _close(got, want)
    # a hit is single-use: the second read recomputes and still agrees
    model.check_step(sources, 0.7, y, 0.001)
    first = rhs(0.7, y, 0)
    second = rhs(0.7, y, 0)
    np.testing.assert_array_equal(first, second)
    # a state that differs in velocity only (cached key is columns 0:7)
    model.check_step(sources, 0.7, y, 0.001)
    moved = y.copy()
    moved[0, 4] += 1e-3
    _close(rhs(0.7, moved, 0), rhs_ref(0.7, moved, 0))
    # an in-place change of the checked array after the check must not be served from the cache
    model.check_step(sources, 0.7, y, 0.001)
    y[0, 3] += 5.0
    _close(rhs(0.7, y, 0), rhs_ref(0.7, y, 0))


def test_an_unnormalised_quaternion_far_from_unit_length_matches() -> None:
    normal = rail_plane_normal(12.0)
    for scale in (0.5, 1e-3, 3.0, 1e3):
        y = _state(normal, 2.2)[np.newaxis]
        y[0, 7:11] *= scale
        _close(*_pair(_models(), _world(), normal, y))
        _close(*_pair(_models(), _world(), normal, np.concatenate([y, y])))
