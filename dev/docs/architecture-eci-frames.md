# Architecture: shared vector core, inertial integration, launch-site frames

## Кратко (RU)

- Это проект решения, кода ещё нет. Утверждает пользователь.
- Одно общее 3D-ядро для всех моделей: каждая сила возвращает вектор, сумма сил одна, уравнение `m·a = ΣF` одно. Модели различаются только тем, откуда берётся ось ракеты и есть ли уравнение моментов.
- Силы не знают о Земле. Они получают `v_rel = v − v_air`, а `v_air = Ω×r + ветер` собирается отдельно, на стороне окружения.
- Состояние точечной массы: положение (3), скорость (3), масса. `V`, `θ`, `ψ` вычисляются из него.
- Интегрируем в неподвижной системе NED0 (NED площадки в момент зажигания). Это та же ECI с началом координат на площадке. Результаты выдаём в NED(t), которая вращается с Землёй. Дата не нужна.
- Плоская Земля остаётся вариантом по умолчанию. Расхождение с текущими результатами около 3e-7 м при шаге 0.01 с (рельс 84°).
- Вращающаяся Земля: эллипсоид WGS84 и гравитация с J2. Простая сфера даёт ложный снос около 18 м, больше самого эффекта вращения.
- Что важнее для полёта с апогеем 3.4 км: плотность по высоте меняет апогей на 205 м, боковой ветер 5 м/с сдвигает падение на 640 м, вращение Земли даёт 2 м и 10 м.
- Найдена ошибка в текущем коде: при строго вертикальном пуске сопротивление на спуске разгоняет ракету, расчёт падает. Векторная форма это исправляет.
- Порядок: A (векторное ядро, плоская Земля), W (ветер), B (вращение). Остановиться можно после любого этапа.

## Table of contents

- [1. Scope and evidence](#1-scope-and-evidence)
- [2. Corrections to the accepted proposal](#2-corrections)
- [3. Frames](#3-frames)
- [4. Earth shape, down, altitude](#4-earth)
- [5. Gravity](#5-gravity)
- [6. Shared core and equations of motion](#6-equations)
- [7. State, trajectory, metrics](#7-state)
- [8. Numerical conditioning and run time](#8-conditioning)
- [9. Config surface](#9-config)
- [10. Verification](#10-verification)
- [11. Benefit versus cost](#11-benefit)
- [12. Effect on wind, 6DOF and RP-028..RP-033](#12-effects)
- [13. 3D to 2D: what the interface must allow](#13-projection)
- [14. Decisions](#14-decisions)
- [15. Tickets](#15-tickets)
- [16. Rejected options and risks](#16-rejected)

<a id="1-scope-and-evidence"></a>
## 1. Scope and evidence

Baseline: the finished, in-QA rail-phase code in `wt/rail-phase` (`rhs_point.py`, `simulations/flight.py::_integrate_with_rail`). This document supersedes `architecture-stage2.md` §19, which said the gravity direction alone selects the frame. That stops being true once the Earth rotates.

In scope: the shared translational core, the point-mass model on it, frames, gravity, rail phase, outputs, configuration. Not in scope: the design of M2/M3, a controller, a noise feature, a reduced 2D model.

Numbers marked **[P]** come from a throwaway prototype written for this design, not from product code. Reference flight: the sounding-rocket constants of `tests/unit/simulations/test_rail_phase.py` (8.5 kg, 12 m rail at 84° elevation and 133° azimuth, constant `Cd` 0.5, constant density), latitude 39.39° N, elevation 160 m, RK4 at 0.01 s. Apogee is 3388 m above the pad, ballistic landing at 54.2 s. No test suite was run.

<a id="2-corrections"></a>
## 2. Corrections to the accepted proposal

The proposal holds, with these changes:

1. **NED0 is for integration, not for reporting.** The pad leaves the frozen origin at 360 m/s, so it is about 19.5 km away at landing. Every user-facing position and velocity uses NED(t).
2. **One rotation term is still required, on the rail only.** The rail is a constraint and itself accelerates towards the Earth's axis. The along-rail equation must subtract that acceleration (§6.5). Free flight has no Coriolis or centrifugal term.
3. **"Down" is not the direction of gravitation.** It is the plumb line: gravitation plus the centrifugal effect. A spherical Earth with "down" towards its centre gives a false southward pull of 0.017 m/s², about 25 m over 55 s without drag [P].
4. **The planned "ellipsoidal" gravity direction cannot be used in an inertial frame.** The ellipsoid normal is the plumb line, so it already contains the centrifugal tilt. `gravity.tex` presents it as the partner of the J2 magnitude; that pairing double-counts (§5).
5. **A velocity state holds no attitude at rest.** On the pad `v_rel = 0`, so the rail direction becomes an explicit input.
6. **Flat mode must not reproduce one current result.** For an exactly vertical launch the current code applies drag in the direction of motion during descent, because `V` goes negative while `D` stays positive. It reports 176 m/s 15 s after apogee instead of 127 m/s [P]. The `d = 1` run ends in `StepFailure` at 58.7 s [P].
7. The site speed is 360 m/s at 39.39° N, not 359.

<a id="3-frames"></a>
## 3. Frames

All frames are right-handed. `t = 0` is ignition.

| Frame | Origin | Axes | Moves? | Used for |
|---|---|---|---|---|
| ECI | Earth's centre | z along the rotation axis; x in the site's meridian plane at ignition | no | definition only |
| **NED0** | pad at ignition | North, East, Down of the site at ignition | no | **integration** |
| **NED(t)** | pad now | North, East, Down of the site now | rotates with Earth | rail, wind, all reported outputs |
| Rocket | centre of mass | `conventions.tex`: x forward, y starboard, z underside | with the vehicle | aerodynamics, later 6DOF |

NED0 is ECI with a constant shift and a constant rotation, so it is inertial and Newton's law needs no extra term.

**Epoch: no date and no sidereal angle.** The Earth and its gravity model are symmetric about the rotation axis, so the absolute angle has no effect. It would matter only for the Sun, stars or satellites, and can then be added as one constant rotation. Longitude also drops out of the dynamics.

**ECEF is not needed as a working frame.** With geodetic latitude φ, everything is written directly in NED axes:

```
p     = (cos φ, 0, −sin φ)                 rotation axis (unit)
Ω     = 7.292115e-5 rad/s · p
N     = R_E / sqrt(1 − e² sin²φ)
r0    = (−N e² sin φ cos φ, 0, −(N(1 − e² sin²φ) + h0))     Earth's centre → pad
R(t)  = rotation about p by angle |Ω| t     NED(t) components → NED0 components
```

Transforms, with `x`, `v` the stored NED0 state and `r = r0 + x`:

```
x_site = R(t)ᵀ (r0 + x) − r0
v_site = R(t)ᵀ (v − Ω × r)          velocity relative to the ground
v_air  = Ω × r + R(t) w_site        velocity of the air
v_rel  = v − v_air                  velocity relative to the air
```

Because `p` is the rotation axis, `R(t) p = p`, so `Ω` has the same components in NED0 and NED(t). In flat mode `Ω = 0`, `R = I`, and NED0 and NED(t) coincide.

<a id="4-earth"></a>
## 4. Earth shape, down, altitude

- `Site.latitude` is **geodetic**: what GPS and maps give, and the angle between the plumb line and the equatorial plane to within arc seconds.
- **Down** is the inward ellipsoid normal at the pad.
- **Altitude** is height along the ellipsoid normal (one closed-form Bowring step from `r`), reported on the same scale as `Site.elevation`. Flat mode uses `elevation − z`. In rotating mode the two differ by about 8 m at 10 km downrange.
- `Site.elevation` is normally above mean sea level, not above the ellipsoid. The difference (tens of metres) changes gravity by about 2e-4 m/s² and is ignored.

The shape and the gravity model must agree, otherwise a rocket at rest feels a sideways pull. Apparent gravity at the pad [P]:

| Earth model | Sideways component | Landing error against WGS84 + J2 |
|---|---|---|
| WGS84 + J2 vector | 5e-6 m/s² | reference |
| Sphere, down to the centre, inverse square | −0.0166 m/s² | 18 m south |
| WGS84 shape, inverse square only | +0.0157 m/s² | 17 m north |
| WGS84, J2 magnitude along the ellipsoid normal | −0.0167 m/s² | 18 m south |

The first row is the only consistent one, and the others are wrong by more than the 10 m rotation effect being modelled. Its vertical value, 9.80071 m/s², matches the WGS84 normal-gravity formula to 5e-5 m/s².

<a id="5-gravity"></a>
## 5. Gravity

Two physically different quantities share the word:

- **Apparent gravity** (what a scale measures): includes the centrifugal effect. `9.80665`, flat-Earth down and the ellipsoid normal belong here. Valid only with a non-rotating Earth.
- **Gravitation** (mass attraction only): inverse square and J2. Valid in an inertial frame with a rotating Earth.

| Model (`gravity.tex`) | Flat Earth | Rotating Earth |
|---|---|---|
| Constant magnitude + flat-Earth direction | yes, default | reject |
| Inverse-square magnitude + flat-Earth direction | acceptable later | reject |
| Inverse square + radial | reject: no Earth centre | reject: inconsistent with WGS84 |
| J2 magnitude + ellipsoidal direction | reject | **reject: double-counts the centrifugal tilt** |
| **J2 as one vector, `g = −∇U`** | reject | **the only model** |

J2 therefore does not fit the magnitude × direction split. It is one new adapter, `models/gravity/j2.py`:

```
z = r·p
g = −μ/r³ · [ r + 1.5 J2 (R_E/r)² ( (1 − 5 z²/r²) r + 2 z p ) ]
```

`CompositeGravity` stays as it is for flat mode.

<a id="6-equations"></a>
## 6. Shared core and equations of motion

### 6.1 Parts

The user's proposal of one 3D core with small per-model differences is sound and is the structure of this design.

| Part | Knows about | Does not know about |
|---|---|---|
| **Surroundings** (`dynamics/surroundings.py`) | Earth model, gravity, atmosphere, wind | rocket, forces |
| **Forces** (`dynamics/forces.py`) | `g`, `v_rel`, density, speed of sound, rocket axes, mass | Earth model, origin of `v_air`, which dynamics model runs |
| **Translation** (`dynamics/translational.py`) | total force, mass | how any force was computed |
| **Axis source** (one small function per model) | state, `v_rel` | forces |
| **Moments** (M2/M3 only, later) | forces and their points of application | the translational equation |

`Surroundings.at(t, position)` returns gravity vector, `v_air`, altitude, density and speed of sound. It is the only place where `Ω × r` and wind are added. Flat Earth, wind and rotation are different inputs to it, and nothing downstream changes.

### 6.2 Force sum

```
v_rel = v − v_air

F_thrust = T(t) x_t
F_aero   = −D(density, Ma, |v_rel|) v̂_rel          point mass; with lift: body-axis coefficients rotated
F_weight = m g
F_total  = F_thrust + F_aero + F_weight + Σ F_extra

dx/dt = v       m dv/dt = F_total       dm/dt = −ṁ(t)
```

- Every force is a function returning `(N, 3)` in NED0 axes. `F_extra` is a tuple of such functions, empty by default.
- `x_t` is the thrust direction. It equals the rocket axis `x_r` unless a misalignment is applied, so a tilted thrust needs no rewrite.
- Use `m dv/dt`, not `d(mv)/dt`. Thrust already contains the momentum of the exhaust. `latex-v2` starts from `d/dt(m ẋ)` and should be corrected when that text is revised.

### 6.3 What differs per model

| Model | Rocket axes | Moment equation | Extra state |
|---|---|---|---|
| Point mass | `x_r = unit(v_rel)` | none | none |
| Rail phase | `x_r = R(t) ê_rail` | none | integrates `(s, ṡ, m)` instead |
| Planar rigid body (later) | integrated attitude, in-plane | one component | attitude and rate |
| 6DOF (later) | integrated quaternion | three components | quaternion and rates |

Layouts share the fields `pos`, `vel`, `mass` and add only what they need. The point mass carries no attitude states.

**Planar motion is a constraint, not a set of zeros.** With `n` the unit normal of the chosen plane, a planar model applies two projections in one place:

```
F_total → F_total − (F_total · n) n          M → (M · n) n
```

The force functions stay fully 3D. The removed part `F_total · n` can be recorded, so the user sees what the constraint discards.

- Planar motion arises by itself on flat Earth when wind and thrust lie in the plane, the aerodynamics are symmetric and there is no roll. The projection then removes nothing and is only a safeguard against round-off.
- It discards something real with crosswind, out-of-plane thrust, roll coupling or a rotating Earth. Planar models should therefore be offered for flat Earth only.

The point mass needs no planar variant: it is 3D and stays in a plane by itself when the forces do.

### 6.4 Pointing of the point mass

`x_r = unit(v_rel)`, evaluated from the current state at every RK4 stage. This is the user's rule `x̂_r,k+1 = v̂_k` without the one-step delay (decision D1).

Fallback: if `|v_rel| < v_eps` (1e-6 m/s), `x_r` is the rail direction, carried along with the Earth. After burnout this has no effect, since thrust and drag are both zero there. A motor still burning while the rocket stops in the air is outside what this model can describe, and the result there is not meaningful.

Limits to state in the docs:

- The rocket always points into the relative wind, so there is no angle of attack and no restoring moment.
- Thrust-magnitude noise is represented properly.
- A thrust misalignment only bends the path: a constant 0.5° tilt moves the landing point by 169 m [P], while a real stable rocket would turn back towards the airflow. That response needs M2/M3.
- Wind is usable, but the turn into the relative wind at rail exit is instantaneous. This is the limit of a very stable rocket.

### 6.5 Rail and hold-down

On the rail the vehicle has one degree of freedom, so the phase integrates `(s, ṡ, m)`: travel, speed along the rail, mass. With `ê` the constant rail direction in NED(t) and `x_r = R(t) ê`:

```
position  x = R(t)(r0 + s ê) − r0
velocity  v = R(t)( ṡ ê + Ω × (r0 + s ê) )
s̈ = x_r · F_total / m − x_r · ( Ω × (Ω × r) )
```

`F_total` is the same sum as in §6.2, evaluated at that position and velocity, so drag and wind need no special rail version. The last term is the rail's own acceleration. The Coriolis part is exactly perpendicular to the rail and drops out.

- Hold-down is unchanged: `ṡ ≤ 0`, `s ≤ 0` and `s̈ ≤ 0` keep `s` and `ṡ` at zero while propellant burns. The pad is then exactly at rest, with no drift to correct.
- Release is unchanged: permanent, per member, with the bisected in-step release time. The state is mapped once with the formulas above.
- On the pad they give `v = Ω × r0`, the required initial velocity.

### 6.6 Perturbations that are random

Not designed here, only allowed. The rule: draw once per grid step and per member, before integration, from the existing seed; hold the value across all four RK4 stages and across the sub-steps of the release step. Never draw inside the equations of motion.

A function of `t` alone cannot do this. The last stage of step `k` and the first stage of step `k+1` have the same `t` but need different samples. Force functions therefore also receive `step`, set by the flight loop. A later noise feature must also define its bandwidth, because the effect of held noise depends on the step size.

<a id="7-state"></a>
## 7. State, trajectory, metrics

New layout `point_cartesian`: `(("pos", 3), ("vel", 3), ("mass", 1))`, `n_state = 7`. The field names match the existing 6DOF placeholder.

**`d = 1/2/3` goes away.** The model is always 3D. Vertical flight is a 90° rail.

`types/frames.py::LaunchFrame` (layer L0, pure numpy) holds `earth`, `latitude`, `elevation` and implements the transforms of §3 and §4. `Trajectory` gains one field, `frame`.

| Accessor | Meaning | Change for callers |
|---|---|---|
| `altitude` | §4 | none |
| `speed` | `‖v_site‖`, relative to the ground | none, same meaning as `V` today |
| `flight_path_angle`, `heading` | from `v_site`; NaN below `v_eps` | NaN at rest is new |
| `position_site`, `velocity_site` | `(N, K, 3)` in NED(t) | new |
| `downrange` | horizontal distance from the pad in NED(t) | new |
| `aux["axis_elevation"]`, `aux["axis_azimuth"]` | rocket axis: rail value on the rail, `v_rel` direction afterwards | new, always defined |

- **Metrics:** `apogee`, `apogee_time` and `rail_exit_speed` keep their code and meaning. New: `landing_point` (North, East in NED(t)) at the first descending crossing of the pad elevation.
- **Ensemble axis:** unchanged, `(N, K, ·)`. Rail direction is per member, `(N, 3)`. The launch site is shared by all members.
- **Callers:** tests that read `h`, `V`, `theta`, `psi`, `x`, `y` columns or call `point_state(d=...)` have to move to accessors, mainly `test_rail_phase.py`, `test_flight.py`, `test_vacuum_ballistic.py`, `test_rhs_point.py`, `test_state.py`, `test_trajectory.py` and `test_select.py`.

<a id="8-conditioning"></a>
## 8. Numerical conditioning and run time

**Precision.** Double precision resolves 9.3e-10 m at 6.4e6 m, so an Earth-centred state would also be accurate enough. The pad-centred origin is preferred for another reason: flat mode then uses the same state, with no offset that has no meaning on a flat Earth. Positions grow to about 20 km because the pad moves. Inertial integration agrees with an explicit-Coriolis integration on the same grid to 2e-9 m at 0.01 s [P].

**Run time.** Time per evaluation of the right-hand side, one machine, prototype against the current function [P]:

| Ensemble size | Current `V, θ, ψ` | Vector, flat | Vector, WGS84 |
|---|---|---|---|
| 1 | 98 µs | 65 µs | 164 µs |
| 1000 | 213 µs | 237 µs | 582 µs |

The prototype omits some of the layers of the final structure, so expect somewhat more. The flat vector form costs about the same as today. Rotation roughly doubles to triples it. For a single flight the NumPy call overhead dominates, so dropping a dimension would save little.

A separate 2D model is therefore not justified for simulation. It is justified for a controller or optimizer that needs few states or derivatives. It would be a deliberate exception, checked against the core in a planar case, and is not designed here.

<a id="9-config"></a>
## 9. Config surface

```toml
[environment]
earth = "flat"        # default; or "wgs84"
```

| `earth` | `environment.gravity` | Rotation |
|---|---|---|
| `"flat"` | required, as today | none |
| `"wgs84"` | must be absent: J2 is implied | Earth rate |

Making `gravity` absent for `wgs84` means no invalid combination can be written. A validator on `Environment` rejects both wrong cases with a message that explains why. Gravity-model compatibility inside flat mode stays in the wiring, since `config/` may not import the registry.

Existing scenario files stay valid and keep their physics. `CURRENT_SCHEMA_VERSION` goes to 2, because the stored trajectory layout changes. Both launch-site frames follow from `Site`; the user configures neither.

<a id="10-verification"></a>
## 10. Verification

**Flat mode, no wind, against the current code**, same grid, position difference over the whole flight [P]:

| Rail elevation | dt 0.02 | dt 0.01 | dt 0.005 |
|---|---|---|---|
| 84° | 4.2e-6 m | 2.9e-7 m | 1.8e-8 m |
| 89° | 2.0e-6 m | 1.3e-7 m | 7.7e-9 m |
| 89.9° | 1.8e-3 m | 1.1e-4 m | 6.8e-6 m |

The factor of 16 per halved step shows that both converge to the same solution. Near-vertical apogees differ more because `dθ/dt = −g cos θ / V` changes very fast there; the vector form has no such term.

Acceptance: at 0.01 s and elevation ≤ 89°, position within 1e-5 m and rail-exit speed within 1e-9 relative. Speed within 1e-5 m/s is a proposed value, not yet measured. At 90° compare the ascent only, and check the descent against the closed-form fall with drag.

**Wind, flat Earth:** after burnout, a flight in uniform wind must equal the windless flight seen from a frame moving with the air.

**Rotating mode**, each check independent of the code under test:

| Check | Expected | Prototype |
|---|---|---|
| Held on the pad for 60 s | NED(t) position and velocity zero to round-off | by construction |
| Free equations with a support force equal to minus apparent weight | stays at the pad | to be done |
| Drop from 1000 m, no drag | eastward `Ω cos φ · g t³ / 3` = 0.537 m | 0.537 m |
| Vertical shot at 258 m/s, no drag | westward `4/3 · Ω cos φ · v³/g²` = 13.43 m | 13.44 m |
| Flight from rail release to landing against explicit Coriolis + centrifugal in NED(t), same grid | agreement | 2e-9 m |
| Jacobi constant, no thrust or drag | conserved | 2e-13 relative |
| Apparent gravity at the pad | along Down, equals normal gravity | 5e-6, 5e-5 m/s² |

The explicit-Coriolis comparison must use the same RK4 grid. Against an adaptive integrator the difference was 0.2 m; on the same grid it vanished, so it comes from how the two step over kinks in the thrust and mass-flow curves, not from the frames.

New tolerances go into `tests/tolerances.py`.

<a id="11-benefit"></a>
## 11. Benefit versus cost

Change relative to today's flat model for the reference flight [P]:

| Change | Apogee | Landing point |
|---|---|---|
| **Air density varying with altitude** | **+205 m** | **130 m** |
| **Uniform crosswind of 5 m/s** | −24 m | **642 m** |
| Earth rotation alone (against flat with local gravity) | +1.8 m | 10.3 m, mostly west |
| Local gravity 9.8007 instead of 9.80665, still flat | +1.2 m | 0.2 m |
| Rotation and local gravity together | +3.0 m | 10.2 m |

Other azimuths give 0.3 to 2.1 m of apogee and 6 to 11 m of landing shift from rotation.

So the rotating Earth is worth about 0.05% of apogee at this scale, far below the uncertainty in drag, thrust and wind. Its value is correctness for longer flights and a clean base for 6DOF and navigation. The vector core has the larger practical benefit: free force composition, wind, a real 3D state and the vertical-descent fix.

Today the simulator evaluates density at the pad for the whole flight, because `drag(t, V)` receives no altitude. That is inert with the constant atmosphere, the only one registered, but becomes a real error when RP-033 registers ISA (decision D5).

<a id="12-effects"></a>
## 12. Effect on wind, 6DOF and RP-028..RP-033

- **Wind** enters only through `v_air`. `WindModel.velocity` returns a speed-like array today and must return NED(t) components `(N, 3)`. Only the zero-wind model is registered, so one uniform-wind model is needed to make wind usable.
- **6DOF** adds a quaternion and body rates to the same state, and its own axis source and moment equation. The quaternion becomes rocket → NED0, so the rigid-body equations also need no rotation terms. In flat mode this equals the rocket → NED definition already in the docs.

| Ticket | Relation |
|---|---|
| RP-028, RP-030, RP-031 | independent, can proceed now |
| RP-032 (LaTeX) | independent content; the LaTeX folder layout is changing in `wt/latex-v3`, agree on the target first |
| RP-033 (ISA wiring) | shares `registry.py` and `test_flight.py`; do not run in parallel with this work. Its rule "`flight.py` stays untouched" leaves density fixed at the pad, so EF-1 should land before it |

Order: land `wt/rail-phase`, then EF-1, finish stage 4, then EF-2 onward.

<a id="13-projection"></a>
## 13. 3D to 2D: what the interface must allow

A later question, recorded here only to keep it possible.

**State.** Choose a vertical plane with heading ψc, for example the rail azimuth or the current heading. From `position_site = (n, e, d)` and `velocity_site`:

```
ξ  =  n cos ψc + e sin ψc          along the plane
η  = −n sin ψc + e cos ψc          out of the plane, dropped
V₂ = sqrt(vξ² + vd²),   θ₂ = atan2(−vd, vξ)
```

The 2D model uses `(ξ, altitude, V₂, θ₂, m)`. `η` and `vη` measure what the projection loses and should be reported, not hidden.

**Aerodynamics**, for a rocket with at least three identical, evenly spaced fins and small incidence:

- 3D → 2D: set the out-of-plane angle to zero. `C_X`, `C_Z`, `C_m` at `(Ma, α_z)` remain; `C_Y`, `C_l`, `C_n` vanish by symmetry.
- 2D → 3D: use the total angle `α_T = atan(sqrt(tan²α_y + tan²α_z))`, look up the 2D normal-force and moment coefficients at `(Ma, α_T)`, and split them between the two body axes in proportion to `tan α_y` and `tan α_z`, with the signs of `conventions.tex`.
- This fails for roll moments, canted fins, asymmetric airbrakes and large incidence, where the full 3D table is needed.

**Interface consequences:** the design already exposes `position_site`, `velocity_site` and `v_rel`. When lift arrives, `FlowState` needs a second, optional angle. Nothing has to change now. In this point-mass model both angles are zero.

<a id="14-decisions"></a>
## 14. Decisions

### D1. Rocket axis from velocity

| Option | Pros | Cons |
|---|---|---|
| **A. `unit(v_rel)` at every RK4 stage (recommended)** | keeps the accuracy of RK4; no dependence on the previous step | none for this model |
| B. Axis from the previous step, held | literally the user's formula; simple to explain | first order: 0.8 m landing error at 0.01 s, 0.37 m at 0.005 s, against 0.03 to 0.05 m for A [P] |
| C. Keep the `V, θ, ψ` equations | already built; compact | no general forces; singular at `V = 0`; vertical-descent bug |

### D2. Earth model for the rotating option

| Option | Pros | Cons |
|---|---|---|
| **A. WGS84 + J2 (recommended)** | consistent without tricks; takes GPS latitude as is; closed form | more mathematics than a sphere |
| B. Sphere + inverse square, Down set to the plumb line | shorter gravity formula | needs its own definitions of latitude and altitude; not prototyped |
| C. Constant 9.80665 converted to gravitation by adding the centripetal term | reuses the current gravity model | brings back the term the user wants to avoid |

### D3. Migrating the state layout

| Option | Pros | Cons |
|---|---|---|
| A. Replace at once | shortest path | old and new cannot be compared in the same code |
| **B. Add alongside, prove equality, then delete the old one (recommended)** | the equality test exists before anything is removed | two models exist for a few tickets |
| C. Keep both permanently | `d = 1/2` stay available | two sets of equations, one with a known bug |

### D4. Origin of the inertial state

| Option | Pros | Cons |
|---|---|---|
| **A. Pad at ignition, NED0 axes (recommended)** | same state in flat and rotating mode; readable numbers | "ECI" appears only as a definition |
| B. Earth's centre, classic ECI | textbook form | flat mode needs a separate state or an artificial offset |

Both give the same physics and sufficient precision.

### D5. Altitude-dependent drag

| Option | Pros | Cons |
|---|---|---|
| **A. Separate small ticket first, EF-1 (recommended)** | largest apogee gain; results unchanged with the constant atmosphere | touches code that EF-5 later deletes |
| B. Only within the new core | no throwaway change | RP-033 would produce ISA runs with pad density until then |
| C. Leave it | no work | an apogee error about 100 times the rotation effect |

### D6. How far to go now, and in what order

| Option | Pros | Cons |
|---|---|---|
| A. Phase A only (vector core, flat Earth) | bug fix, 3D state, extra forces | neither wind nor ECI |
| **B. A, then wind (W), then rotation (B) (recommended)** | every phase has its own reference; largest effects first; can stop after any phase | nine or ten tickets in total |
| C. A, then rotation, then wind | ECI sooner | 10 m effect before a 640 m effect |

The order suggested to the user is right. In phase B, `Ω × r`, gravitation, initial velocity and the moving rail must be switched on together by the single `earth` option. Any subset is physically inconsistent: J2 gravitation without rotation alone shifts the landing point by 19 m [P]. The pieces can still be coded and tested separately.

### D7. One core or separate models

| Option | Pros | Cons |
|---|---|---|
| **A. Shared 3D core, planar models by projection (recommended)** | each force written and tested once; models stay comparable; flat run time as today | planar models compute a third component they discard |
| B. Separate equations per model | each model minimal | every force and bug fix repeated three times |
| C. Always integrate 6DOF, freeze what is unused | a single state layout | unused states, needs inertia data for a point mass, small steps for fast rotation |

<a id="15-tickets"></a>
## 15. Tickets

Run in order; none is `parallel_safe`. All are for `developer`. Every ticket starts with failing tests and keeps the existing suite green. `src/` must not contain project or competition names (`test_layering.py`).

### Phase A: vector core, flat Earth, no wind

**[EF-1] Drag receives altitude** (S). Spec: §11, D5. depends_on: `wt/rail-phase` landed.
- Files: `dynamics/rhs_point.py`, `simulations/flight.py`, their tests.
- `drag(t, V)` becomes `drag(t, altitude, V)`; density and speed of sound are evaluated at the current altitude.
- Accept: constant-atmosphere results are identical; a test atmosphere with falling density raises the apogee.

**[EF-2] Cartesian layout and `LaunchFrame`, flat** (M). Spec: §3, §7. depends_on: EF-1.
- Files: `types/state.py`, `types/frames.py` (new), `types/trajectory.py`, their tests.
- Accept: accessors of §7 match hand-computed values; `to_dict` round-trips with the frame; old layouts still work.

**[EF-3] Shared core: surroundings, forces, translation, point-mass axis** (M). Spec: §6.1 to §6.4, §6.6. depends_on: EF-2.
- Files: `dynamics/surroundings.py` (new), `dynamics/forces.py`, `dynamics/translational.py` (new), their tests.
- `v_air` is zero, but `v_rel = v − v_air` is already in place. The planar projection is not built until a planar model needs it.
- Accept: each force has the right direction; an extra force changes acceleration by exactly `F/m`; drag opposes motion in ascent and descent; the fallback axis never yields NaN; batch equals single; `forces.py` imports nothing about Earth or wind.

**[EF-4] Flight loop with the rail in `(s, ṡ, m)`** (M). Spec: §6.5, §6.6, §10. depends_on: EF-3.
- Files: `simulations/point_flight.py` (new), `simulations/flight.py` (branch on the new layout), `tests/tolerances.py`, tests.
- Accept: the flat-mode tolerances of §10 against the old model; the cases of `test_rail_phase.py` hold for the new layout (hold-down, short burst, permanent release, mixed ensemble); `step` is constant across the stages of a step; vertical descent matches the closed form.

**[EF-5] Switch over and delete the old model** (M). Spec: §7, §9. depends_on: EF-4 and the user's acceptance of the comparison.
- Files: `dynamics/select.py`, `dynamics/rhs_point.py` (delete), `types/state.py`, `simulations/flight.py`, `config/schema_version.py`, affected tests, `flight.tex`, `rail.tex`, `states.tex`.
- `Scenario.dynamics = "point"` uses the new layout; `d` is removed; schema version 2; `Implements:` lines move together with their equation labels, or `test_model_docs.py` fails.
- Accept: no reference to `point_state` remains; demo scenario metrics are unchanged within §10.

### Phase W: wind on flat Earth

**[EF-6] Wind as a vector** (S). Spec: §3, §10, §12. depends_on: EF-5, RP-033 landed.
- Files: `models/protocols.py`, `models/wind/zero.py`, `models/wind/uniform.py` (new), `models/registry.py`, `dynamics/surroundings.py`, `simulations/flight.py`, wind text, tests.
- Config gives speed and the direction the wind blows **from**, as in weather reports.
- Accept: the wind check of §10; zero wind is identical to EF-5; `forces.py` is unchanged.

### Phase B: rotating Earth

**[EF-7] WGS84 frame and J2 gravitation** (M). Spec: §3 to §5. depends_on: EF-5.
- Files: `constants.py`, `types/frames.py`, `models/gravity/j2.py` (new), `constants.tex`, `gravity.tex`, tests.
- Accept: transforms invert each other; apparent gravity matches normal gravity (§4); altitude is exact above the pad. `constants.tex` gains the rotation rate, which `noninertial.tex` cites but the table lacks.

**[EF-8] `environment.earth` option** (S). Spec: §6.5, §9, D6. depends_on: EF-6, EF-7.
- Files: `config/environment.py`, `dynamics/surroundings.py`, `simulations/flight.py`, `simulations/point_flight.py`, tests, one scenario file.
- Switches on air rotation, gravitation, initial velocity and the moving rail together.
- Accept: existing scenarios load unchanged; both invalid gravity cases are rejected with a clear message; `forces.py` is unchanged.

**[EF-9] Independent rotating-Earth checks and `landing_point`** (M). Spec: §10. depends_on: EF-8.
- Files: `tests/analytic/test_rotating_earth.py` (new), `metrics/flight.py` and its tests.
- Accept: every row of the rotating table passes; the explicit-Coriolis reference is written in the test, not imported.

**[EF-10] LaTeX: frames and the 3D to 2D note** (S). Spec: §3 to §6, §13. depends_on: EF-9 and an agreed LaTeX folder.
- `noninertial.tex` becomes the frames section, with the fictitious terms kept as the cross-check; `gravity.tex` separates apparent gravity from gravitation.

<a id="16-rejected"></a>
## 16. Rejected options and risks

Rejected:
- **Adding Coriolis terms to the current model.** Cheapest for rotation alone, but it keeps `V, θ, ψ` and contradicts the user's direction. It is used as a test reference only.
- **Real sidereal time.** No effect on the result (§3).
- **EGM2008 or a geoid.** Already declined in `gravity.tex`; far more detail than this scale needs.
- **Integrating the rail phase in the inertial state with a projection.** It would drift off the rail and make the hold-down approximate.

Risks:
- Test migration in EF-5 is the largest piece of work. The side-by-side comparison in EF-4 has to pass first.
- `wt/latex-v3` moves the LaTeX tree that `check_model_docs.py` reads. The target folder must be settled before EF-5.
- `wt/openrocket-aero` branched before the rail fix, so `test_flight.py` may conflict.
- Run time of the final code has not been measured against the performance budgets.
- Time steps that straddle kinks in the thrust curve cause apogee errors of 0.02 to 1.4 m in both formulations [P]. That is comparable to the rotation effect and not addressed here.
