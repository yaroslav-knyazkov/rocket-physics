"""`dynamics/planar_body.py` -- L2: the fast planar 3DOF right-hand side (architecture-dof-ekf §3.2,
§4.8), a dedicated form of the plane-locked rigid body of `rigid_body.py`.

The public contract is unchanged: the state is the 14 columns `(pos, vel, mass, quat, omega)`.
What changes is how a stage is evaluated. A planar rocket's attitude lives in a one-parameter
family: with `e_h = (n_y, -n_x, 0)` the horizontal direction in the plane, `d` Down and `n` the
plane normal, the body axes at pitch `theta` are

    x_b = cos(theta) e_h - sin(theta) d,   y_b = n,   z_b = sin(theta) e_h + cos(theta) d,

so the quaternion is `q = cos(theta/2) a + sin(theta/2) b` with the two fixed unit quaternions
`a = q(e_h, n, d)` and `b = a (x) (0, 0, 1, 0)`. The right-hand side reads `(cos theta, sin theta)`
from `q` with one product, does the loads in the plane with scalars (the two in-plane components
of every force, the pitch moment) and writes the 14 derivatives back. There is no rotation
matrix, no cross product, no 3x3 solve, and no quaternion rebuilt after a step. For one member
(the predictor's case) the arithmetic is done on Python floats: at that size a numpy call costs
more than the number it computes.

The result is the same arithmetic as the plane-locked 6DOF rocket, up to round-off:

* a stage's `q` is not normalised (RK4 combinations), and neither is `dq/dt = 1/2 q (x) (0,
  omega)`; `theta` is read from `q / |q|`, as `rotation_matrix` does;
* `v_rel`, the force and the rate are projected onto the plane, so the out-of-plane component of
  each is exactly what the plane lock removes.

The fast path assumes what the plane lock keeps true: a horizontal unit normal, a quaternion in
the plane's family, a velocity in the plane. When a state breaks that (a start that is not in the
plane yet, say) the step is evaluated by the reference right-hand side (`make_rigid_rhs` with
`normal`) instead, so the answer is never different, only slower.

The air, the mass properties and the normal-force slope at the start of a step are worked out
once: `check_planar_step` needs them for the step-size limits and the first RK4 stage needs them
again at the same state (`StepCache`). The stage itself takes the normal force at its own angle of
attack (`LiftingAero.normal_force`); the slope in `Shared` is the `alpha -> 0` limit the step-size
limits use.

Implements: eq:flight:planar-constraint
"""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import NamedTuple

import numpy as np

from rocket_physics.dynamics.attitude import quat_from_matrix, quat_multiply
from rocket_physics.dynamics.axis import point_mass_axis
from rocket_physics.dynamics.loads import (
    BodyContext,
    FlowAngles,
    RigidBodyModels,
    air_around,
)
from rocket_physics.dynamics.parachute import chute_drag_vector
from rocket_physics.dynamics.rigid_body import (
    hold_in_plane,
    make_rigid_rhs,
    planar_sources,
    refuse_long_damping_step,
    refuse_long_pitch_step,
)
from rocket_physics.dynamics.surroundings import Conditions
from rocket_physics.dynamics.translational import (
    Air,
    ForceSources,
    ModelOutput,
    StepRHS,
    canopy_density,
    total_force,
)
from rocket_physics.types.frames import REST_SPEED_EPS
from rocket_physics.types.state import sixdof_state

_COLUMNS = sixdof_state().slices
_QUAT, _OMEGA = _COLUMNS["quat"], _COLUMNS["omega"]
_N_BODY = sixdof_state().n_state

#: A state is "in the plane" when the quaternion is within this of the plane's family and the
#: velocity along the normal is below `OUT_OF_PLANE_SPEED` (m/s). Round-off is 1e-16.
IN_PLANE_TOL = 1e-12
OUT_OF_PLANE_SPEED = 1e-9


class PlaneFrame:
    """The fixed numbers of one plane: `e_h` (two horizontal components), the unit quaternions
    `a`, `b` of the pitch family as the columns of `basis` `(4, 2)`. `valid` is False when the
    normal is not a horizontal unit vector, and the fast path is never used then."""

    def __init__(self, normal: np.ndarray) -> None:
        n = np.asarray(normal, dtype=float)
        self.normal = n
        self.n0, self.n1 = float(n[0]), float(n[1])
        self.e0, self.e1 = self.n1, -self.n0
        self.valid = abs(float(n[2])) < 1e-12 and abs(float(n @ n) - 1.0) < 1e-12
        axes = np.array([[self.e0, self.n0, 0.0], [self.e1, self.n1, 0.0], [0.0, 0.0, 1.0]])
        a = quat_from_matrix(axes)
        b = quat_multiply(a, np.array([0.0, 0.0, 1.0, 0.0]))
        self.basis = np.stack([a, b], axis=-1)  # (4, 2)
        self.basis_t = np.ascontiguousarray(self.basis.T)
        self.a = tuple(float(x) for x in a)
        self.b = tuple(float(x) for x in b)

    def coordinates(self, quat: np.ndarray) -> np.ndarray:
        """`|q| (cos(theta/2), sin(theta/2))`, `(N, 2)`: `q` in the family's basis."""
        return quat @ self.basis

    def in_family(self, quat: np.ndarray, coordinates: np.ndarray) -> bool:
        """True when `q` is `coordinates` in the basis, to `IN_PLANE_TOL` (NaN: False)."""
        return bool(np.abs(quat - coordinates @ self.basis_t).max() <= IN_PLANE_TOL)

    def velocity_in_plane(self, vel: np.ndarray) -> bool:
        return bool(np.abs(vel[:, 0] * self.n0 + vel[:, 1] * self.n1).max() <= OUT_OF_PLANE_SPEED)


def pitch_trig(coordinates: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """`(cos theta, sin theta)` of the pitch whose half angle has `(cos, sin)` proportional to
    the two coordinates."""
    c2, s2 = coordinates[:, 0] ** 2, coordinates[:, 1] ** 2
    norm_sq = c2 + s2
    return (c2 - s2) / norm_sq, 2.0 * coordinates[:, 0] * coordinates[:, 1] / norm_sq


def fast_hold_in_plane(frame: PlaneFrame, y: np.ndarray) -> np.ndarray:
    """`hold_in_plane` for states in the plane's family: the quaternion to unit length (scalar
    part non-negative), the body rate to its y part. Any other state goes through the reference."""
    quat = y[:, _QUAT]
    coordinates = frame.coordinates(quat)
    if not (frame.valid and frame.in_family(quat, coordinates)):
        return hold_in_plane(y, frame.normal)
    held = y.copy()
    unit = coordinates / np.sqrt(np.sum(coordinates * coordinates, axis=-1, keepdims=True))
    unit_quat = unit @ frame.basis_t
    held[:, _QUAT] = np.where(unit_quat[:, :1] < 0.0, -unit_quat, unit_quat)
    held[:, 11] = 0.0
    held[:, 13] = 0.0
    return held


# -- what a stage needs from the air and the mass -----------------------------------------------


class Shared(NamedTuple):
    """The state-dependent inputs both the step-size check and the first stage need: the
    surroundings, the air, the Mach number, `x_cg`, `I_yy` and the small-angle normal-force slope
    and CP (the step-size limits use them; `None` where only a stage asked, which takes the normal
    force at its own angle of attack instead)."""

    where: Conditions
    air: Air
    mach: np.ndarray
    x_cg: np.ndarray
    i_yy: np.ndarray
    slope: np.ndarray | None
    x_cp: np.ndarray | None


def evaluate_shared(
    sources: ForceSources, rigid: RigidBodyModels, t: float, y: np.ndarray, limits: bool = True
) -> Shared:
    """The shared inputs at `y`; `limits=False` skips the small-angle slope (a stage does not
    read it)."""
    where, air, mach = air_around(sources, t, y[:, 0:3], y[:, 3:6])
    x_cg, i_yy = rigid.mass.pitch_properties(y[:, 6])
    slope, x_cp = rigid.lifting.normal_slope(mach) if limits else (None, None)
    return Shared(where, air, mach, x_cg, i_yy, slope, x_cp)


class StepCache:
    """One `Shared`, kept by the step-size check for the stage that follows it at the same
    state. Taking it empties the cache, so a stale entry is never read twice."""

    def __init__(self) -> None:
        self._sources: ForceSources | None = None
        self._t = 0.0
        self._key: np.ndarray | None = None
        self._value: Shared | None = None

    def put(self, sources: ForceSources, t: float, y: np.ndarray, value: Shared) -> None:
        self._sources, self._t, self._key, self._value = sources, t, y[:, 0:7].copy(), value

    def take(self, sources: ForceSources, t: float, y: np.ndarray) -> Shared | None:
        value, key = self._value, self._key
        hit = (
            value is not None
            and self._sources is sources
            and self._t == t
            and np.array_equal(key, y[:, 0:7])  # type: ignore[arg-type]
        )
        self._sources = self._key = self._value = None
        return value if hit else None


def check_planar_step(rigid: RigidBodyModels, shared: Shared, t: float, dt: float) -> None:
    """The step-size limits of `check_rigid_step` (pitch oscillation, then pitch damping) from
    `shared`; same formulas, same messages."""
    air = shared.air
    assert shared.slope is not None and shared.x_cp is not None  # the check asked for the limits
    dynamic_pressure = 0.5 * air.state.density * air.speed**2  # type: ignore[union-attr]
    stiffness = dynamic_pressure * rigid.reference_area * shared.slope * (shared.x_cp - shared.x_cg)
    omega_n = np.sqrt(np.maximum(stiffness, 0.0) / shared.i_yy)
    refuse_long_pitch_step(float(np.max(omega_n, initial=0.0)), t, dt)
    speed = np.where(air.speed > 0.0, air.speed, np.inf)
    scale = dynamic_pressure * rigid.reference_area * rigid.reference_diameter**2 / (2.0 * speed)
    decay = scale * (abs(rigid.c_mq) / shared.i_yy)
    refuse_long_damping_step(float(np.max(decay, initial=0.0)), t, dt)


# -- the right-hand side ------------------------------------------------------------------------


def make_planar_rhs(
    sources: ForceSources,
    rigid: RigidBodyModels,
    mass_flow_rate: Callable[[float], ModelOutput],
    rail_direction: np.ndarray,
    chute_cd_area: np.ndarray | None,
    frame: PlaneFrame,
    cache: StepCache,
) -> StepRHS:
    """The free-flight RHS of planar states `(N, 14)`; see the module docstring."""
    normal = frame.normal
    sources = planar_sources(sources, normal)
    under_canopy = None if chute_cd_area is None else chute_cd_area > 0.0
    if under_canopy is not None and not under_canopy.any():
        under_canopy = None
    reference: list[StepRHS] = []

    def reference_rhs(t: float, y: np.ndarray, step: int) -> np.ndarray:
        if not reference:
            reference.append(
                make_rigid_rhs(
                    sources, rigid, mass_flow_rate, rail_direction, chute_cd_area, normal
                )
            )
        return reference[0](t, y, step)

    if not frame.valid:
        return reference_rhs

    e0, e1 = frame.e0, frame.e1
    basis_t = frame.basis_t
    a, b = frame.a, frame.b
    n0, n1 = frame.n0, frame.n1
    geometry = rigid.thrust_geometry
    thrust_x, _, thrust_z = (float(v) for v in geometry.direction())
    area, diameter, c_mq = rigid.reference_area, rigid.reference_diameter, rigid.c_mq
    nozzle, offset_z = geometry.nozzle_station, geometry.offset_z
    jet = rigid.jet_damping
    has_actuators = bool(rigid.actuators) or bool(rigid.actuator_state_rates)
    all_canopy = under_canopy is not None and bool(under_canopy.all())
    chute_open = chute_cd_area is not None and bool(chute_cd_area.any())
    scalar_ok = not (has_actuators or sources.extra_forces or chute_open)
    same_flow_rate = mass_flow_rate is rigid.mass_flow_rate
    # scalar forms of the aerodynamic coefficients where the models have them (else the array call)
    axial_float = getattr(rigid.axial, "at_float", None)
    normal_float = getattr(rigid.lifting, "normal_force_float", None)

    def point_acceleration(t: float, step: int, pos, vel, mass) -> np.ndarray:  # type: ignore[no-untyped-def]
        force = total_force(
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
        return force / mass[:, np.newaxis]

    def one_member(t: float, y: np.ndarray, step: int) -> np.ndarray | None:
        """Everything on Python floats, for one member with no actuator, extra force or canopy.
        `None` when the state is not in the plane's family."""
        row = y[0].tolist()
        q0, q1, q2, q3 = row[7:11]
        c = q0 * a[0] + q1 * a[1] + q2 * a[2] + q3 * a[3]
        s = q0 * b[0] + q1 * b[1] + q2 * b[2] + q3 * b[3]
        off = max(
            abs(q0 - c * a[0] - s * b[0]),
            abs(q1 - c * a[1] - s * b[1]),
            abs(q2 - c * a[2] - s * b[2]),
            abs(q3 - c * a[3] - s * b[3]),
        )
        if not (off <= IN_PLANE_TOL and abs(row[3] * n0 + row[4] * n1) <= OUT_OF_PLANE_SPEED):
            return None
        norm_sq = c * c + s * s
        cos_t = (c * c - s * s) / norm_sq
        sin_t = 2.0 * c * s / norm_sq
        rate = row[12]
        mass = row[6]

        shared = cache.take(sources, t, y)
        if shared is None:
            shared = evaluate_shared(sources, rigid, t, y, limits=False)
        air = shared.air
        state = air.state
        assert state is not None  # air_around refused a missing atmosphere
        vr = air.v_rel[0].tolist()
        speed = air.speed.item()
        mach = shared.mach
        x_cg = shared.x_cg.item()
        v_h = vr[0] * e0 + vr[1] * e1
        v_d = vr[2]
        u = v_h * cos_t - v_d * sin_t
        w = v_h * sin_t + v_d * cos_t
        moving = speed >= REST_SPEED_EPS
        alpha_t = abs(math.atan2(w, u)) if moving else 0.0
        q_dyn = 0.5 * state.density.item() * speed**2

        if sources.thrust_at_altitude is None:
            magnitude = sources.thrust(t)
        else:
            magnitude = sources.thrust_at_altitude(t, air.altitude)
        thrust = np.asarray(magnitude, dtype=float).item()
        f_x = thrust * thrust_x
        f_z = thrust * thrust_z
        moment = offset_z * f_x - (x_cg - nozzle) * f_z
        if axial_float is None:
            c_axial = rigid.axial(mach, np.array([alpha_t])).item()
        else:
            c_axial = axial_float(mach, alpha_t)
        f_x -= q_dyn * area * c_axial
        sign_w = (w > 0.0) - (w < 0.0)
        if normal_float is None:
            c_n_arr, x_cp_arr = rigid.lifting.normal_force(mach, np.array([alpha_t]))
            c_n, x_cp = c_n_arr.item(), x_cp_arr.item()
        else:
            c_n, x_cp = normal_float(mach, alpha_t)
        normal_force = -q_dyn * area * c_n * sign_w
        f_z += normal_force
        moment -= (x_cg - x_cp) * normal_force
        if moving:
            moment += q_dyn * area * diameter * (diameter / (2.0 * speed)) * c_mq * rate
        flow = np.asarray(rigid.mass_flow_rate(t)).item() if (jet or same_flow_rate) else 0.0
        if jet:
            moment -= flow * (nozzle - x_cg) ** 2 * rate
        dm = -flow if same_flow_rate else -np.asarray(mass_flow_rate(t)).item()

        g = shared.where.g[0].tolist()
        force_h = f_x * cos_t + f_z * sin_t + mass * (g[0] * e0 + g[1] * e1)
        force_d = -f_x * sin_t + f_z * cos_t + mass * g[2]
        acceleration_h = force_h / mass
        half_rate = 0.5 * rate
        spin_c, spin_s = -s * half_rate, c * half_rate  # d(c, s)/dt
        dy = np.zeros_like(y)
        dy[0] = (
            row[3],
            row[4],
            row[5],
            acceleration_h * e0,
            acceleration_h * e1,
            force_d / mass,
            dm,
            spin_c * a[0] + spin_s * b[0],
            spin_c * a[1] + spin_s * b[1],
            spin_c * a[2] + spin_s * b[2],
            spin_c * a[3] + spin_s * b[3],
            0.0,
            moment / shared.i_yy.item(),
            0.0,
        )
        return dy

    def rhs(t: float, y: np.ndarray, step: int) -> np.ndarray:
        if scalar_ok and under_canopy is None and y.shape == (1, _N_BODY):
            fast = one_member(t, y, step)
            return reference_rhs(t, y, step) if fast is None else fast
        pos, vel, mass = y[:, 0:3], y[:, 3:6], y[:, 6]
        dy = np.zeros_like(y)
        dy[:, 0:3] = vel
        dy[:, 6] = -np.asarray(mass_flow_rate(t))
        if all_canopy:  # a point mass: no moment, the attitude and the wheels stay as they are
            dy[:, 3:6] = point_acceleration(t, step, pos, vel, mass)
            return dy
        quat = y[:, _QUAT]
        coordinates = frame.coordinates(quat)
        if not (frame.in_family(quat, coordinates) and frame.velocity_in_plane(vel)):
            return reference_rhs(t, y, step)
        cos_t, sin_t = pitch_trig(coordinates)
        rate = y[:, 12]  # omega_y, the only body rate of a planar rocket

        shared = cache.take(sources, t, y)
        if shared is None:
            shared = evaluate_shared(sources, rigid, t, y, limits=False)
        where, air, mach, x_cg = shared.where, shared.air, shared.mach, shared.x_cg
        v_rel, speed, state = air.v_rel, air.speed, air.state
        assert state is not None  # air_around refused a missing atmosphere
        v_h = v_rel[:, 0] * e0 + v_rel[:, 1] * e1
        v_d = v_rel[:, 2]
        u = v_h * cos_t - v_d * sin_t  # relative velocity along the axis
        w = v_h * sin_t + v_d * cos_t  # and across it, in the plane
        moving = speed >= REST_SPEED_EPS
        alpha_t = np.where(moving, np.abs(np.arctan2(w, u)), 0.0)
        dynamic_pressure = 0.5 * state.density * speed**2

        # body-axes force components (x along the axis, z across it) and the pitch moment
        if sources.thrust_at_altitude is None:
            magnitude = sources.thrust(t)
        else:
            magnitude = sources.thrust_at_altitude(t, air.altitude)
        thrust = np.broadcast_to(np.asarray(magnitude, dtype=float), mass.shape)
        f_x = thrust * thrust_x
        f_z = thrust * thrust_z
        moment = offset_z * f_x - (x_cg - nozzle) * f_z
        f_x = f_x - dynamic_pressure * area * rigid.axial(mach, alpha_t)
        c_n, x_cp = rigid.lifting.normal_force(mach, alpha_t)
        normal_force = -dynamic_pressure * area * c_n * np.sign(w)
        f_z = f_z + normal_force
        moment = moment - (x_cg - x_cp) * normal_force
        arm = diameter / (2.0 * np.where(moving, speed, 1.0))
        moment = moment + np.where(moving, dynamic_pressure * area * diameter * arm, 0.0) * (
            c_mq * rate
        )
        if jet:
            flow_rate = np.broadcast_to(
                np.asarray(rigid.mass_flow_rate(t), dtype=float), x_cg.shape
            )
            moment = moment - flow_rate * (nozzle - x_cg) ** 2 * rate

        # NED forces: the weight, a canopy, actuators, extra forces
        ned = mass[:, np.newaxis] * where.g
        if chute_open:
            ned = ned + chute_drag_vector(canopy_density(state), v_rel, chute_cd_area)  # type: ignore[arg-type]
        state_rates: list[np.ndarray] = []
        if has_actuators:
            context = BodyContext(
                t,
                step,
                pos,
                vel,
                mass,
                quat,
                y[:, _OMEGA],
                y[:, _N_BODY:],
                air,
                mach,
                _flow(moving, u, w, alpha_t),
            )
            for actuator in rigid.actuators.values():
                loads = actuator(context)
                ned = ned + loads.force
                moment = moment + loads.moment[:, 1]
            state_rates = [rate_of(context) for rate_of in rigid.actuator_state_rates]
        for extra in sources.extra_forces:
            ned = ned + extra(t, step, pos, vel, mass, air)

        force_h = f_x * cos_t + f_z * sin_t + ned[:, 0] * e0 + ned[:, 1] * e1
        force_d = -f_x * sin_t + f_z * cos_t + ned[:, 2]
        acceleration_h = force_h / mass
        dy[:, 3] = acceleration_h * e0
        dy[:, 4] = acceleration_h * e1
        dy[:, 5] = force_d / mass
        turn = np.empty_like(coordinates)  # d(coordinates)/dt = omega/2 (-s, c)
        turn[:, 0] = -coordinates[:, 1]
        turn[:, 1] = coordinates[:, 0]
        dy[:, _QUAT] = (0.5 * rate)[:, np.newaxis] * (turn @ basis_t)
        dy[:, 12] = moment / shared.i_yy
        if state_rates:
            dy[:, _N_BODY:] = np.concatenate(state_rates, axis=-1)
        if under_canopy is not None:  # mixed: the canopy members are point masses
            held = under_canopy[:, np.newaxis]
            dy[:, 3:6] = np.where(held, point_acceleration(t, step, pos, vel, mass), dy[:, 3:6])
            dy[:, _QUAT] = np.where(held, 0.0, dy[:, _QUAT])
            dy[:, 12] = np.where(under_canopy, 0.0, dy[:, 12])
            if state_rates:
                dy[:, _N_BODY:] = np.where(held, 0.0, dy[:, _N_BODY:])
        return dy

    return rhs


def _flow(moving: np.ndarray, u: np.ndarray, w: np.ndarray, alpha_t: np.ndarray) -> FlowAngles:
    """The flow angles of a planar rocket (no sideslip) for the actuators."""
    zero = np.zeros_like(u)
    return FlowAngles(
        alpha=np.where(moving, np.arctan2(w, u), zero),
        beta=zero,
        alpha_t=alpha_t,
        phi=np.where(moving, np.arctan2(zero, w), zero),
    )
