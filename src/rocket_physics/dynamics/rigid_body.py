"""`dynamics/rigid_body.py` -- L2: the equations of motion of a rigid rocket (architecture-dof-ekf
§3.4, §4.7, §4.8, §5.3), shared by the planar and the 6DOF model.

The state is `(pos, vel, mass, quat, omega)`, 14 columns (`types/state.py`). `make_rigid_rhs` sums
the loads of `dynamics/loads.py` and gives

    dpos/dt = v,   m dv/dt = F,   dm/dt = -mdot,   dq/dt = 1/2 q (x) (0, omega),
    I domega/dt = M - omega x (I omega)                          (rotational.py)

**Planar constraint.** With a plane normal `n` (horizontal, body `y_b = n`) the motion is held in
the vertical plane through the rail:

    v_air -> v_air - (v_air . n) n          the wind in the plane only
    F     -> F - (F . n) n                  a force out of the plane is dropped
    M     -> (M . e_y) e_y,  omega -> (omega . e_y) e_y      so  I_yy domega_y/dt = M_y

Implements: eq:flight:planar-constraint

**Under a canopy** (`chute_cd_area > 0` for a member) the member moves as a point mass: the force
is the point-mass force (the rocket axis along the relative wind), no moment, no rotation.

Also here: the largest time step the pitch oscillation allows, and the per-sample outputs of the
loads (angle of attack, centre of pressure, static margin, ...).
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import replace

import numpy as np

from rocket_physics.dynamics.attitude import quat_from_matrix, rotation_matrix
from rocket_physics.dynamics.axis import point_mass_axis
from rocket_physics.dynamics.loads import BodyAxes, RigidBodyModels, air_around, total_loads
from rocket_physics.dynamics.rotational import rigid_body_rates
from rocket_physics.dynamics.surroundings import Conditions, Surroundings
from rocket_physics.dynamics.translational import (
    Air,
    ForceSources,
    ModelOutput,
    StepRHS,
    total_force,
)
from rocket_physics.errors import ModelError
from rocket_physics.types.state import sixdof_state

_COLUMNS = sixdof_state().slices
_QUAT, _OMEGA = _COLUMNS["quat"], _COLUMNS["omega"]
_N_BODY = sixdof_state().n_state  # the columns after `omega` belong to actuators

#: The step must keep `omega_n dt` below this: RK4 then follows an oscillation to about 1e-4 per
#: cycle (its stability limit is 2.8).
MAX_OMEGA_DT = 0.3

#: A decay rate `lambda` (1/s) needs `lambda dt` below this for RK4 to be stable (limit 2.8) and
#: to decay at about the right rate.
MAX_DECAY_DT = 1.0


# -- the plane ----------------------------------------------------------------------------------


def in_plane(vector: np.ndarray, normal: np.ndarray) -> np.ndarray:
    """`v - (v . n) n`, the part of `v` `(N, 3)` in the plane of unit normal `n`."""
    return vector - (vector @ normal)[:, np.newaxis] * normal


def about_body_y(vector: np.ndarray) -> np.ndarray:
    """The body-y part of `vector` `(N, 3)` (body axes): a moment or rate about the plane normal."""
    kept = np.zeros_like(vector)
    kept[:, 1] = vector[:, 1]
    return kept


class _InPlaneAir(Surroundings):
    """The same surroundings with the wind reduced to its part in the plane. `base` is the
    surroundings as they are, to read what was dropped."""

    def __init__(self, base: Surroundings, normal: np.ndarray) -> None:
        self.base, self._normal = base, normal

    def altitude(self, pos: np.ndarray) -> np.ndarray:
        return self.base.altitude(pos)

    def at(self, t: float | np.ndarray, pos: np.ndarray) -> Conditions:
        where = self.base.at(t, pos)
        v_air = where.v_air.reshape(-1, 3)
        return replace(where, v_air=in_plane(v_air, self._normal).reshape(where.v_air.shape))


def planar_sources(sources: ForceSources, normal: np.ndarray) -> ForceSources:
    """`sources` with the wind reduced to the plane of normal `n` (already so: unchanged)."""
    if isinstance(sources.surroundings, _InPlaneAir):
        return sources
    return replace(sources, surroundings=_InPlaneAir(sources.surroundings, normal))


def _as_found(surroundings: Surroundings) -> Surroundings:
    """The surroundings before `planar_sources` reduced their wind."""
    return surroundings.base if isinstance(surroundings, _InPlaneAir) else surroundings


def hold_in_plane(y: np.ndarray, normal: np.ndarray) -> np.ndarray:
    """Put states `(N, n_state)` back in the plane: the rocket axis loses its part along `n`,
    `y_b = n`, `z_b = x_b x n`, and the body rate keeps its y part. Idempotent.

    Implements: eq:flight:planar-constraint
    """
    held = y.copy()
    x_b = rotation_matrix(y[:, _QUAT])[:, :, 0]
    x_b = in_plane(x_b, normal)
    x_b /= np.linalg.norm(x_b, axis=-1, keepdims=True)
    y_b = np.broadcast_to(normal, x_b.shape)
    axes = np.stack([x_b, y_b, np.cross(x_b, y_b)], axis=-1)
    held[:, _QUAT] = quat_from_matrix(axes)
    held[:, _OMEGA] = about_body_y(y[:, _OMEGA])
    return held


# -- the equations of motion --------------------------------------------------------------------


def make_rigid_rhs(
    sources: ForceSources,
    rigid: RigidBodyModels,
    mass_flow_rate: Callable[[float], ModelOutput],
    rail_direction: np.ndarray,
    chute_cd_area: np.ndarray | None = None,
    normal: np.ndarray | None = None,
) -> StepRHS:
    """The free-flight RHS of states `(N, 14 + m)`. `normal` holds the motion in a plane (planar
    3DOF); `None` is the full 6DOF. `rail_direction` `(N, 3)` is the axis of a member under a
    canopy that has no relative wind. `chute_cd_area` `(N,)` is `C_D S` of the open canopies."""
    if normal is not None:
        sources = planar_sources(sources, normal)
    under_canopy = None if chute_cd_area is None else chute_cd_area > 0.0
    if under_canopy is not None and not under_canopy.any():
        under_canopy = None

    def rhs(t: float, y: np.ndarray, step: int) -> np.ndarray:
        pos, vel, mass = y[:, 0:3], y[:, 3:6], y[:, 6]
        quat, omega = y[:, _QUAT], y[:, _OMEGA]
        loads = total_loads(
            sources, rigid, t, step, y, BodyAxes.from_quaternion(quat), chute_cd_area
        )
        force, moment = loads.force_ned, loads.moment_body
        if normal is not None:
            force, moment, omega = (
                in_plane(force, normal),
                about_body_y(moment),
                about_body_y(omega),
            )
        quat_rate, omega_rate = rigid_body_rates(quat, omega, moment, loads.inertia)
        acceleration = force / mass[:, np.newaxis]
        if under_canopy is not None:  # a point mass: no moment, the attitude stays as it is
            point_force = total_force(
                sources,
                t,
                step,
                pos,
                vel,
                mass,
                lambda v_hat: point_mass_axis(v_hat, rail_direction),
                chute_cd_area,
                axial_only=False,
            )
            held = under_canopy[:, np.newaxis]
            acceleration = np.where(held, point_force / mass[:, np.newaxis], acceleration)
            quat_rate = np.where(held, 0.0, quat_rate)
            omega_rate = np.where(held, 0.0, omega_rate)
        dy = np.zeros_like(y)
        dy[:, 0:3] = vel
        dy[:, 3:6] = acceleration
        dy[:, 6] = -np.asarray(mass_flow_rate(t))
        dy[:, _QUAT] = quat_rate
        dy[:, _OMEGA] = omega_rate
        rate = loads.actuator_state_rate  # wheel momentum, ...: frozen with the body under a canopy
        if rate is not None:
            dy[:, _N_BODY:] = (
                rate if under_canopy is None else np.where(under_canopy[:, np.newaxis], 0.0, rate)
            )
        return dy

    return rhs


# -- step size ----------------------------------------------------------------------------------


def pitch_frequency(
    sources: ForceSources, rigid: RigidBodyModels, t: float, y: np.ndarray
) -> np.ndarray:
    """`omega_n = sqrt(q S C_Na (x_cp - x_cg) / I_yy)` of each member (rad/s), zero where the
    vehicle is statically unstable (`x_cp` forward of `x_cg`)."""
    _, air, mach = air_around(sources, t, y[:, 0:3], y[:, 3:6])
    x_cg, inertia = rigid.mass.at(y[:, 6])
    return _pitch_frequency(rigid, air, mach, x_cg, inertia)


def _pitch_frequency(
    rigid: RigidBodyModels, air: Air, mach: np.ndarray, x_cg: np.ndarray, inertia: np.ndarray
) -> np.ndarray:
    slope, x_cp = rigid.lifting.normal_slope(mach)
    dynamic_pressure = 0.5 * air.state.density * air.speed**2  # type: ignore[union-attr]
    stiffness = dynamic_pressure * rigid.reference_area * slope * (x_cp - x_cg)
    return np.sqrt(np.maximum(stiffness, 0.0) / inertia[:, 1, 1])


def aerodynamic_decay_rate(
    sources: ForceSources, rigid: RigidBodyModels, t: float, y: np.ndarray, roll: bool = True
) -> np.ndarray:
    """The fastest rate (1/s) at which aerodynamic damping removes body rate, per member:
    `q S d^2 / (2 V) max(|C_lp| / I_xx, |C_mq| / I_yy)`. It grows with speed. A planar run has
    no roll (`roll=False`): only the pitch damping counts."""
    _, air, _ = air_around(sources, t, y[:, 0:3], y[:, 3:6])
    _, inertia = rigid.mass.at(y[:, 6])
    return _decay_rate(rigid, air, inertia, roll)


def _decay_rate(rigid: RigidBodyModels, air: Air, inertia: np.ndarray, roll: bool) -> np.ndarray:
    speed = np.where(air.speed > 0.0, air.speed, np.inf)
    dynamic_pressure = 0.5 * air.state.density * air.speed**2  # type: ignore[union-attr]
    scale = dynamic_pressure * rigid.reference_area * rigid.reference_diameter**2 / (2.0 * speed)
    pitch = abs(rigid.c_mq) / inertia[:, 1, 1]
    return scale * (np.maximum(abs(rigid.c_lp) / inertia[:, 0, 0], pitch) if roll else pitch)


def check_rigid_step(
    sources: ForceSources,
    rigid: RigidBodyModels,
    t: float,
    y: np.ndarray,
    dt: float,
    roll: bool = True,
) -> None:
    """Both step-size checks (pitch oscillation, then damping) from one evaluation of the air and
    the mass properties: they need the same ones, and a step is checked every time."""
    _, air, mach = air_around(sources, t, y[:, 0:3], y[:, 3:6])
    x_cg, inertia = rigid.mass.at(y[:, 6])
    refuse_long_pitch_step(
        float(np.max(_pitch_frequency(rigid, air, mach, x_cg, inertia), initial=0.0)), t, dt
    )
    refuse_long_damping_step(
        float(np.max(_decay_rate(rigid, air, inertia, roll), initial=0.0)), t, dt
    )


def check_damping_step(
    sources: ForceSources,
    rigid: RigidBodyModels,
    t: float,
    y: np.ndarray,
    dt: float,
    roll: bool = True,
) -> None:
    """Refuse a step in which the damping of the body rate (roll especially: `I_xx` is small)
    would be integrated unstably: `lambda dt` over `MAX_DECAY_DT`."""
    worst = float(np.max(aerodynamic_decay_rate(sources, rigid, t, y, roll), initial=0.0))
    refuse_long_damping_step(worst, t, dt)


def refuse_long_damping_step(worst: float, t: float, dt: float) -> None:
    if worst * dt > MAX_DECAY_DT:
        raise ModelError(
            f"the time step {dt:g} s is too long for the aerodynamic damping: it removes body "
            f"rate at {worst:.1f} 1/s at t = {t:.3f} s, so rate * dt = {worst * dt:.2f} "
            f"(limit {MAX_DECAY_DT:g}). Set integration.max_step to at most "
            f"{MAX_DECAY_DT / worst:.4f} s."
        )


def attitude_unit(y: np.ndarray) -> np.ndarray:
    """States `(N, n_state)` with the attitude quaternion back to unit length (after a step)."""
    held = y.copy()
    held[:, _QUAT] /= np.linalg.norm(y[:, _QUAT], axis=-1, keepdims=True)
    return held


def check_step_size(
    sources: ForceSources, rigid: RigidBodyModels, t: float, y: np.ndarray, dt: float
) -> None:
    """Refuse a step in which RK4 would not follow the pitch oscillation: `omega_n dt` over
    `MAX_OMEGA_DT`."""
    omega_n = pitch_frequency(sources, rigid, t, y)
    refuse_long_pitch_step(float(np.max(omega_n, initial=0.0)), t, dt)


def refuse_long_pitch_step(worst: float, t: float, dt: float) -> None:
    if worst * dt > MAX_OMEGA_DT:
        raise ModelError(
            f"the time step {dt:g} s is too long for the pitch oscillation: omega_n = {worst:.1f} "
            f"rad/s at t = {t:.3f} s, so omega_n * dt = {worst * dt:.2f} (limit {MAX_OMEGA_DT:g}). "
            f"Set integration.max_step to at most {MAX_OMEGA_DT / worst:.4f} s, or make the "
            "rocket less stable (a smaller normal-force slope or a CP closer to the CG)."
        )


# -- outputs ------------------------------------------------------------------------------------


def rigid_body_aux(
    sources: ForceSources,
    rigid: RigidBodyModels,
    t: np.ndarray,
    y: np.ndarray,
    released: np.ndarray,
    normal: np.ndarray | None = None,
) -> dict[str, np.ndarray]:
    """What the loads say at every stored sample, each `(N, K)`: `alpha`, `beta`, `alpha_total`
    (rad), `mach`, `dynamic_pressure` (Pa), `x_cg`, `x_cp` (m aft of the nose), `static_margin`
    (calibers), `pitch_moment` (N m), `pitch_rate` (rad/s) and, for a planar run,
    `crosswind_dropped` (m/s, the wind along the plane normal) and `out_of_plane_force` (N).

    The loads are those of the body: an actuator and an extra force are left out, and a sample
    after the canopy released the attitude (`released`, `(N, K)`) is NaN (there is no attitude
    to read). `x_cp` and the margin follow the build-up/table at the sample's Mach number and
    angle of attack."""
    n_members, n_samples = y.shape[:2]
    flat = y.reshape(n_members * n_samples, -1)
    times = np.tile(t, n_members)
    bare = replace(sources, extra_forces=())
    body = replace(rigid, actuators={}, actuator_state_rates=())
    if normal is not None:
        bare = planar_sources(bare, normal)
    loads = total_loads(bare, body, times, 0, flat, BodyAxes.from_quaternion(flat[:, _QUAT]))
    x_cp = body.lifting.normal_force(loads.mach, loads.flow.alpha_t)[1]
    shape = (n_members, n_samples)
    aux = {
        "alpha": loads.flow.alpha,
        "beta": loads.flow.beta,
        "alpha_total": loads.flow.alpha_t,
        "mach": loads.mach,
        "dynamic_pressure": loads.dynamic_pressure,
        "x_cg": loads.x_cg,
        "x_cp": x_cp,
        "static_margin": (x_cp - loads.x_cg) / body.reference_diameter,
        "pitch_moment": loads.moment_body[:, 1],
        "pitch_rate": flat[:, _OMEGA][:, 1],
    }
    if normal is not None:
        wind = _as_found(sources.surroundings).at(times, flat[:, 0:3]).v_air
        aux["crosswind_dropped"] = wind @ normal
        aux["out_of_plane_force"] = loads.force_ned @ normal
    return {name: np.where(released, np.nan, value.reshape(shape)) for name, value in aux.items()}
