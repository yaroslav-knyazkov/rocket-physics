"""`dynamics/rhs_point.py` -- L2: M1, the zero-lift gravity turn (§5.4.1). **THE ONLY DYNAMICS
MODEL IN SCOPE** (RP-008).

Implements: eq:flight:newton
Implements: eq:flight:m1
Implements: eq:rail:kinematics
Implements: eq:rail:along
Implements: eq:rail:holddown

Thrust and drag act *exactly* along the velocity vector, so the angle of attack is identically
zero and the vehicle's orientation *is* its velocity direction. Attitude is therefore present
but **kinematically derived -- there is no rotational equation and no torque anywhere in this
model**:

```
dV/dt = (T - D)/m - g*sin(theta)
dtheta/dt = -g*cos(theta) / V          # normal to the velocity -- gravity turn, no torque
dx/dt =  V*cos(theta)*cos(psi)
dy/dt =  V*cos(theta)*sin(psi)         # d = 3 only
dh/dt =  V*sin(theta)
dpsi/dt = 0                            # no side force -> heading constant
dm/dt = -mdot(t)
```

**Sign of `V`.** `V` is the signed coordinate along the `theta` direction. In an exactly vertical
flight (`d=1`, or `theta = pi/2` exactly) `theta` never flips at apogee, so `V` goes negative on
descent. Drag always opposes the motion, so `D` enters `dV/dt` as `sign(V)*D(|V|)`: for `V >= 0`
exactly the historical `D(V)` (even at `V = 0`), for `V < 0` the drag acts upwards. The drag
callable is always handed the magnitude `|V|`. Near-vertical but not exact flights flip `theta`
through `-pi/2` at apogee instead and keep `V > 0`; both describe the same physical motion.

**This is NOT a frozen/fixed-attitude model.** A frozen-attitude model would hold `theta`
constant regardless of the velocity direction, which implies a non-zero angle of attack and a
lift force this model then ignores -- physically inconsistent, and a different model from this
one (the optional, deferred M2.5 `rhs_frozen.py` noted in `task-stage1.md`, not built here). M1
instead lets `theta` *follow* the velocity, so alpha = 0 is an identity, not an assumption
bolted on afterwards. Do not reinterpret this module's equations to hold `theta` fixed.

**Dimension-parametric** (`d in {1, 2, 3}`, `types/state.py`'s `point_state`): one
implementation covers vertical ascent (`d=1`, `theta` is identically `pi/2` and is not a stored
state column, so the `dtheta/dt` equation drops out entirely), the planar gravity turn (`d=2`,
`theta` is a real state) and the 3D case (`d=3`, where `psi` is a real state but constant --
d=3 buys *orientation of the trajectory plane*, not out-of-plane motion).

**The `V -> 0` guard.** `dtheta/dt` is singular at `V = 0` -- exactly the state at ignition and
near-exactly a vertical apogee. Below the declared `v_eps` threshold, `dtheta/dt` is held at
zero (the RHS must never raise on out-of-domain input, §10) rather than evaluated -- this is the
one real numerical trap in M1. It is **not** a launch-pad guard: at ignition `V` is ~0 and an
RK4 intermediate stage can see a slightly negative `V`, so `dtheta/dt = -g*cos(theta)/V` would be
huge for a stage or two and `theta` would jump. The launch is therefore never run through M1
from rest -- see the rail phase below.

**Launch-rail phase** (`make_point_mass_rail_rhs`, `rail.tex` "Simplified"). While the vehicle
is on the rail the attitude is locked (`dtheta/dt = dpsi/dt = 0`) and the motion is along the rail
only (`v = V*e_rail`, `m dV/dt = (weight + thrust + aero).e_rail`, `eq:rail:along`); drag acts
against the sign of `V`. On the pad the vehicle is held: `V <= 0`, travel `s <= 0` and a
non-positive along-rail force give `dV/dt = 0` and zero velocity (`eq:rail:holddown`), mass still
burning. Deciding *when the rail is released* (travel reaches `L_rail`, permanent) needs per-
member memory, which a pure `rhs(t, y)` cannot hold; that lives in
`simulations/flight.py::run_flight`, which hands over to the M1 RHS above.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

import numpy as np

from rocket_physics.dynamics.forces import net_axial_force
from rocket_physics.errors import ModelError
from rocket_physics.numerics.integrator import RHS
from rocket_physics.types.state import State

#: Below this speed (m/s), `dtheta/dt` is held at zero rather than evaluated -- `-g*cos(theta)/V`
#: is singular at `V = 0` (§5.4.1). Not a tunable buried in config: a caller with a different
#: requirement passes its own `v_eps` to `make_point_mass_rhs`.
DEFAULT_V_EPS = 1e-6


def _scalar_field(y: np.ndarray, slices: dict[str, slice], name: str) -> np.ndarray:
    """`y[..., slices[name]]` squeezed to drop the width-1 trailing axis -- every point-layout
    field is a scalar (width 1), the same convention `Trajectory._scalar_field` uses."""
    return y[..., slices[name]].squeeze(-1)


#: Every model-output callable `make_point_mass_rhs` takes may return either a plain scalar or
#: an ndarray (numpy broadcasts a scalar against the ensemble axis for free, and the trivial
#: test adapters in `models/*/constant.py`/`zero.py` do exactly that) -- `np.asarray(...)`
#: inside `rhs` normalises either shape before use.
ModelOutput = np.ndarray | float

#: `drag(t, altitude, speed)`: drag force magnitude for the speed `|V|` at the given altitude
#: above sea level (both per ensemble member).
DragFn = Callable[[float, np.ndarray, np.ndarray], ModelOutput]


def make_point_mass_rhs(
    layout: State,
    *,
    gravity_magnitude: Callable[[np.ndarray], np.ndarray],
    thrust: Callable[[float], ModelOutput],
    drag: DragFn,
    mass_flow_rate: Callable[[Any], ModelOutput],
    v_eps: float = DEFAULT_V_EPS,
) -> RHS:
    """Build the `Integrator`-shaped `RHS` closure for `layout` (must be the `"point"` kind,
    §5.4.1). `gravity_magnitude(altitude)`, `thrust(t)`, `drag(t, altitude, V)` and
    `mass_flow_rate(t)` are the model outputs this module assembles -- force assembly itself
    (`T - D`) is `dynamics/forces.py`'s `net_axial_force`. `altitude` is the state's `h` (above
    sea level), so the atmosphere is read where the vehicle is, in every RK4 stage."""
    if layout.kind != "point":
        raise ModelError(
            f"make_point_mass_rhs: layout.kind must be 'point' (§5.4.1), got {layout.kind!r}"
        )
    d = layout.d
    assert d is not None  # guaranteed by point_state() whenever layout.kind == "point"
    slices = layout.slices

    def rhs(t: float, y: np.ndarray) -> np.ndarray:
        h = _scalar_field(y, slices, "h")
        v = _scalar_field(y, slices, "V")
        mass = _scalar_field(y, slices, "mass")
        theta = np.full_like(v, np.pi / 2) if d == 1 else _scalar_field(y, slices, "theta")

        g = np.asarray(gravity_magnitude(h))
        # Drag opposes the motion: magnitude from |V|, sign from V. `np.where(v < 0, ...)` rather
        # than `np.sign(v)`: for V >= 0 (incl. +-0) the result is exactly the historical `D(t, V)`
        # -- a drag model that is nonzero at V = 0 still acts there, bit-identically -- and only
        # the descent (V < 0, vertical flight or d=1) flips sign.
        drag_mag = np.asarray(drag(t, h, np.abs(v)))
        drag_on_v = np.where(v < 0.0, -drag_mag, drag_mag)
        axial = net_axial_force(np.asarray(thrust(t)), drag_on_v)

        dstate = np.zeros_like(y)
        dstate[..., slices["V"]] = (axial / mass - g * np.sin(theta))[..., np.newaxis]
        dstate[..., slices["h"]] = (v * np.sin(theta))[..., np.newaxis]
        dstate[..., slices["mass"]] = (-np.asarray(mass_flow_rate(t)))[..., np.newaxis]

        if d >= 2:
            below_v_eps = np.abs(v) < v_eps
            v_safe = np.where(below_v_eps, v_eps, v)  # avoids a division by ~0 in the unused
            # branch below -- np.where evaluates both branches eagerly.
            theta_dot = np.where(below_v_eps, 0.0, -g * np.cos(theta) / v_safe)
            dstate[..., slices["theta"]] = theta_dot[..., np.newaxis]

            psi = _scalar_field(y, slices, "psi") if d == 3 else np.zeros_like(v)
            dstate[..., slices["x"]] = (v * np.cos(theta) * np.cos(psi))[..., np.newaxis]

        if d == 3:
            dstate[..., slices["y"]] = (v * np.cos(theta) * np.sin(psi))[..., np.newaxis]
            # dpsi/dt = 0 (no side force -> heading constant, §5.4.1) -- already zero from
            # np.zeros_like(y) above; no assignment needed.

        return dstate

    return rhs


def rail_travel(layout: State, y: np.ndarray, origin: np.ndarray) -> np.ndarray:
    """Travel `s` along the (fixed) rail direction since `origin`, per member: the displacement
    `y - origin` projected on `e_rail = (cos(th)cos(psi), cos(th)sin(psi), sin(th))` (`d = 1`:
    the vertical; `d = 2`: `psi = 0`). `theta`/`psi` are read from `y` -- they are constant on
    the rail. Shape `(N,)`."""
    slices = layout.slices
    d = layout.d
    dh = _scalar_field(y, slices, "h") - _scalar_field(origin, slices, "h")
    if d == 1:
        return dh
    assert d is not None
    theta = _scalar_field(y, slices, "theta")
    psi = _scalar_field(y, slices, "psi") if d == 3 else np.zeros_like(theta)
    dx = _scalar_field(y, slices, "x") - _scalar_field(origin, slices, "x")
    travel = dx * np.cos(theta) * np.cos(psi) + dh * np.sin(theta)
    if d == 3:
        dy = _scalar_field(y, slices, "y") - _scalar_field(origin, slices, "y")
        travel = travel + dy * np.cos(theta) * np.sin(psi)
    return travel


def make_point_mass_rail_rhs(
    layout: State,
    *,
    gravity_magnitude: Callable[[np.ndarray], np.ndarray],
    thrust: Callable[[float], ModelOutput],
    drag: DragFn,
    mass_flow_rate: Callable[[Any], ModelOutput],
    origin: np.ndarray,
) -> RHS:
    """The along-rail RHS (`rail.tex` "Simplified"): same state layout and model callables as
    `make_point_mass_rhs`, plus `origin` -- the ignition state, shape `(N, n_state)` matching the
    batches the closure is called with, used only to measure the travel `s`."""
    if layout.kind != "point":
        raise ModelError(
            f"make_point_mass_rail_rhs: layout.kind must be 'point' (§5.4.1), got {layout.kind!r}"
        )
    d = layout.d
    assert d is not None
    slices = layout.slices

    def rhs(t: float, y: np.ndarray) -> np.ndarray:
        h = _scalar_field(y, slices, "h")
        v = _scalar_field(y, slices, "V")
        mass = _scalar_field(y, slices, "mass")
        theta = np.full_like(v, np.pi / 2) if d == 1 else _scalar_field(y, slices, "theta")
        psi = _scalar_field(y, slices, "psi") if d == 3 else np.zeros_like(v)

        g = np.asarray(gravity_magnitude(h))
        # Drag opposes the motion: magnitude from |V|, sign from V (zero at rest).
        drag_on_v = np.sign(v) * np.asarray(drag(t, h, np.abs(v)))
        accel = net_axial_force(np.asarray(thrust(t)), drag_on_v) / mass - g * np.sin(theta)

        held = (v <= 0.0) & (rail_travel(layout, y, origin) <= 0.0) & (accel <= 0.0)
        accel = np.where(held, 0.0, accel)
        speed = np.where(held, 0.0, v)

        dstate = np.zeros_like(y)
        dstate[..., slices["V"]] = accel[..., np.newaxis]
        dstate[..., slices["h"]] = (speed * np.sin(theta))[..., np.newaxis]
        dstate[..., slices["mass"]] = (-np.asarray(mass_flow_rate(t)))[..., np.newaxis]
        if d >= 2:
            dstate[..., slices["x"]] = (speed * np.cos(theta) * np.cos(psi))[..., np.newaxis]
        if d == 3:
            dstate[..., slices["y"]] = (speed * np.cos(theta) * np.sin(psi))[..., np.newaxis]
        # dtheta/dt = dpsi/dt = 0: attitude locked to the rail (left zero by np.zeros_like).
        return dstate

    return rhs
