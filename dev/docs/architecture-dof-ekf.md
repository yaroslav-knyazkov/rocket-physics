# Architecture — planar 3DOF, 6DOF, 6DOF→planar reduction, sensors, error-state EKF (stage `dof-ekf`)

## Кратко (RU)

- Документ описывает, как запустить planar 3DOF и 6DOF на **том же** коде, что и точечная масса: одна сумма сил/моментов (`dynamics/loads.py`), а модели отличаются только маленькой «стратегией» (`PointMass`, `Planar(n)`, `SixDof`): откуда берётся ориентация и какая проекция накладывается.
- Раскладка состояния: `(pos, vel, mass, quat, omega)` — первые 7 столбцов совпадают с точечной массой, поэтому `march.py`, события, рельс и парашюты переиспользуются почти без изменений. Planar — это 6DOF с ограничением (силы в плоскость, момент и ω по нормали), а не отдельный набор уравнений.
- Недостающие физические данные (инерция, `C_mq`, `C_lp`, инерция топлива, `C_Nα` выше M=1) — обязательные входы конфигурации при `dynamics != "point"`; значений по умолчанию нет.
- Сведение 6DOF→плоскость (часть B): сравнены 5 методов; рекомендован **плоскость относительной (воздушной) скорости в системе воздушной массы** (Галилеево преобразование): для точечной массы при однородном ветре он точен, при сдвиге ветра ошибка второго порядка `½(Δw⊥/V)²`. Метод из отчёта пользователя (плоскость земной скорости) — частный случай при неизвестном ветре. Нужен выбор пользователя.
- Датчики (часть C): IMU (шум по плотности, нестабильность/случайное блуждание смещения, масштаб, перекос осей, квантование, насыщение, рычаг), барометр (через атмосферу, запаздывание, ошибка порта), GPS (частота, шум, задержка, рычаг антенны, потеря > 4 g), магнитометр. Частоты — через существующие `Task`/`Scheduler`; свой RNG у каждого датчика.
- EKF (часть D): error-state (мультипликативный) фильтр на 15(+1) состояний, предсказание по IMU, коррекции баро/GPS/маг на своих частотах, форма Джозефа, гейтинг по χ², Q/R/P0 из спецификаций датчиков, выставка на столе методом TRIAD (не углы Эйлера — у вертикальной ракеты они вырождаются). Вертикальный KF остаётся. Оценка + ковариация публикуются для контроллеров пользователя (в simulation-3).
- Вне рамок: контроллеры, предсказание апогея, сайзинг тормозов, движение лепестков — у пользователя в simulation-3. Тормоз открывается мгновенно.
- Развилки для пользователя — §15 (8 штук), вопросы для стресс-теста — §17, тикеты по фазам — §19.

## Table of contents

1. [Scope and interpretation](#1-scope)
2. [Inventory: implemented vs stubbed](#2-inventory)
3. [Shared core: one code path](#3-core)
4. [Equations](#4-equations)
5. [Planar 3DOF and 6DOF: run-time behaviour](#5-runtime)
6. [Reducing 6DOF to planar (part B)](#6-reduction)
7. [Sensors (part C)](#7-sensors)
8. [Error-state EKF (part D)](#8-ekf)
9. [Avionics loop inside a flight](#9-avionics)
10. [Config surface](#10-config)
11. [Module layout](#11-layout)
12. [Data flow per step](#12-dataflow)
13. [Test strategy](#13-tests)
14. [Non-functional decisions](#14-nfr)
15. [Decisions required](#15-decisions)
16. [Rejected options](#16-rejected)
17. [Questions to stress-test with the user](#17-questions)
18. [Sources](#18-sources)
19. [Tickets](#19-tickets)

<a id="1-scope"></a>
## 1. Scope and interpretation

What the user (Yaroslav) asked, restated so the tickets can be checked against it:

| Part | Ask | Out of scope here |
|---|---|---|
| A | Planar 3DOF and 6DOF that actually run, on one shared vector code path; models differ only in small swappable parts. Thrust on body axis (+ misalignment), normal force at CP(M, α), pitch/yaw moment about CG, pitch damping `C_mq`, roll (6DOF), variable mass, CG(t), I(t), rail phase/exit, actuator force + moment. Quaternion attitude. Missing data = explicit inputs, never invented. | — |
| — | Point mass: only gravity is non-axial. | A parallel small ticket enforces it; this design keeps the point-mass path bit-identical and does not redesign it. |
| B | The *proper* method to reduce a 3D (6DOF or EKF) state to a planar state, compared and justified, with how wind/attitude are projected, mid-flight initialisation, and how to measure the error. | The user's apogee predictor / controller that consumes it. |
| C | Sensors with artificial noise and rates (IMU, baro, GPS, magnetometer), reading the true state of whichever model runs; reproducible per-sensor RNG; MC-dispersible parameters. | — |
| D | Error-state EKF (pos, vel, attitude error, accel bias, gyro bias, optional baro bias), IMU-driven, baro/GPS/mag at their own rates, Joseph form, gating, Q/R/P0 from specs, pad alignment. Keep the vertical KF. Expose estimate + covariance for external controllers. | Controllers, apogee prediction, air-brake sizing, petal movement, servo/rate limits, comparison harness (all in the user's repo `simulation-3`). Air-brake opening stays instantaneous. |

How the user will use it (report §2.4, §9.1, pp. 7–9, 23–25): controller A in `simulation-3` takes the estimate `x̂` (3D), calls `Reduce(x̂)` to a planar state, and runs a fast planar `Simulate` to predict apogee. So part B's deliverable is a **library function** `reduce(...)` plus a planar model that can start from any mid-flight state, and a validation suite that measures the reduction error. The report's own reduction (velocity plane recalculated each call, crosswind dropped, no error bound) is the baseline to compare against, not the target.

Reference reading used: `architecture-eci-frames.md` §6, §12, §13; `architecture-control.md` J, K, A, H; LaTeX `systems/flight.tex` (eq:flight:m2, eq:flight:m3), `analysis/projection.tex`; the report pp. 5–9 and 23–25.

<a id="2-inventory"></a>
## 2. Inventory: implemented vs stubbed

Read from the code on `main` @ `e8d163c` (worktree `dof-ekf`). "Wired" = used by a run today.

| Piece | File | State | Notes that matter for this design |
|---|---|---|---|
| Dynamics switch | `simulations/flight.py:63` | **stub** | `dynamics != "point"` raises `ModelError`. |
| Point-mass RHS | `dynamics/translational.py` `total_force`, `make_point_rhs` | wired | `total_force` takes `axis_from(v_hat)`; thrust along it, drag `-D v_hat` with `C_D` at α=0; weight; chute; `extra_forces(t, step, pos, vel, mass, air)` (force only, NED). No moment path. |
| Rail | `dynamics/rail.py` | wired | Integrates `(s, ṡ, m)`; axis = rail; friction μN; hold-down. Maps back to the 7-column point state only. |
| Step loop, events | `simulations/march.py` | wired | Hard-codes the point layout: `y[:, 5]` (v_down) for apogee/grounded, `y[:, 6]` (mass), `rest = [n, e, 0, 0, 0, 0, m]`, `_held` builds 7 columns. `StepStart.acceleration()` exists (dv/dt only). No quaternion normalisation. |
| Attitude primitives | `dynamics/attitude.py` | coded, not in flight | `rotation_matrix(q)` (scalar-first, wraps scipy, body→NED), `quaternion_rate`, `rotate_rocket_to_ned`. |
| Rigid-body rates | `dynamics/rotational.py` | coded, used by `simulations/rotation.py` only | `I ω̇ = M − ω×Iω`, constant `I`. No translation. |
| Rotation-only run | `simulations/rotation.py` | coded | Standalone body rotation with an actuator (wheels); proves the actuator `Loads.moment` path. |
| Axis helpers | `dynamics/axis.py` | wired | `point_mass_axis(v_hat, rail)`. |
| Frames | `types/frames.py`, `dynamics/frames.py` | wired | Flat Earth only, NED fixed at the pad; `rail_direction_ned`. |
| State layouts | `types/state.py` | point wired; planar/6dof **placeholders** | `planar_state` = (pos 2, vel 2, pitch, pitch_rate, mass); `sixdof_state` = (pos, vel, quat, omega, mass) — mass last. Both marked "do not extend"; this stage replaces them (§3.2). Only `tests/unit/types/test_state.py`, `test_trajectory.py` use them. |
| Normal force / CP | `models/aerodynamics/openrocket/normal_force.py` | coded, diagnostics only | `normal_force_coefficients(geometry, mach) -> NormalForceBreakdown` (`c_z_alpha`, `x_cp`), α→0 limit, **raises for Ma > 1**. |
| Aero adapters | `models/aerodynamics/linearized.py`, `tabulated.py` | wired for drag only | `AeroCoefficients(drag, lift)`; `lift` semantics differ: linearized returns `C_Zα·α`, tabulated returns `cz(Ma)` ignoring α. Not usable as-is for moments (§4.4). |
| Static margin | `metrics/stability.py` | coded | `static_margin`, `static_margin_history`. |
| CG(t) | `models/mass/centre_of_mass.py` | coded, not in flight | `x_m(t)` with linear burn by **time** (inconsistent with `propellant_use="thrust-curve"`); this design switches to CG as a function of the mass state (§4.5). |
| Inertia | `models/mass/inertia.py` | coded, not in flight | `pitch_inertia`, `inertia_tensor` (parallel axis with reduced mass). |
| Grain inertia | `models/thrust/grain.py` | coded, not in flight | Hollow cylinder, core-burner radius. Grain dimensions are not in the config. |
| Config: inertia | `Rocket.inertia_dry: dict[str, float] = {}` | free-form | Demo uses `{roll, pitch, yaw}`. `Motor.inertia_contribution` (one float) and `Motor.cg_offset` have **undocumented meaning**; not reinterpreted here. `Rocket.cg_dry`, `Motor.propellant_station` exist. |
| Pitch damping `C_mq`, roll damping `C_lp`, fin cant | — | **absent** | Only mentioned in `flight.tex` and `barrowman.py` docstring. |
| Thrust misalignment, nozzle station | — | absent | Nozzle station can be derived from `geometry.total_length` (not invented). |
| Actuators | `actuators/interface.py`, `point_mass.py`, `airbrake.py`, `reaction_wheels.py` | wired (point mass: force only) | `Loads(force NED, moment body about CG)`; `VehicleState` already has `attitude`, `rate`, `alpha`. `point_mass_force` refuses `makes_moment`. Air brake force along `-v_hat`, instantaneous/rate-limited extension. |
| Sensors | `models/sensors/noisy.py`, `quantities.py`, `config/sensors.py` | wired (accel + baro in the vertical loop) | `SensorSpec(noise_std, bias, bias_std, resolution, sample_rate_hz)`; scalar or shaped; `sensor_rng(seed, name)`. No density-based noise, bias drift, scale factor, misalignment, saturation, lag, lever arm, GPS, magnetometer (all listed as "left out" in architecture-control H). |
| Baro height | `estimation/pressure_height.py` | wired | ISA inversion table, `height_std(p, σ_p)`. |
| Linear KF | `estimation/kalman.py` | wired | `Gaussian`, `predict`, `update` (Joseph form). No gating. |
| Vertical KF | `estimation/vertical.py` | wired | `[h, v, b]`, accel as input, assumes the rail elevation for the whole climb (documented error with wind). **Kept unchanged.** |
| Loop | `control/tasks.py` (`Task`, `Scheduler`), `simulations/control_loop.py` (`FlightControl`, `VerticalSensing`) | wired | Tasks with rate + latency on the step grid; `FlightControl` is specific to the vertical filter + one scalar command + point-mass actuator force. |
| Monte Carlo | `simulations/monte_carlo.py`, `config/dispersion.py` | wired | Dotted-path dispersion of any numeric scenario field; per-sample child seed → `scenario.seed`; sensors draw from `sensor_rng(seed, name)`. |
| LaTeX checker | `tools/check_model_docs.py`, `tests/test_model_docs.py` | blocking | Every `Implements: eq:x` in `src/` must exist as `\label{eq:x}` in `dev/docs/latex/`, and every label must be implemented or exempt. `flight.tex` already has `eq:flight:m2`, `eq:flight:m3` marked `\notsim`. New labels in §4 need LaTeX entries in the same ticket (or the pending mechanism used on `main`). |
| Layering | `tools/layers.py` | blocking | `models`=L1; `dynamics`, `numerics`, `estimation`, `actuators`, `control`=L2; `simulations`, `metrics`=L3. New top-level packages must be registered there. |

<a id="3-core"></a>
## 3. Shared core: one code path

<a id="3-1"></a>
### 3.1 Principle

One force-and-moment sum serves every model. A model is a **`Dynamics` strategy** that answers four small questions; everything else (surroundings, forces, rail, events, parachutes, actuators, sensors, logging) is shared.

| Question | `PointMass` | `Planar(n)` | `SixDof` |
|---|---|---|---|
| Where are the body axes? | From `v_rel` (`x_b = v̂_rel`, zero-roll frame, §4.9); rail direction when at rest | Integrated quaternion, kept in the plane | Integrated quaternion |
| Which moment equation? | none | `I_yy ω̇_n = M·n` (one component) | full Euler `I ω̇ = M − ω×Iω + M_jet` |
| Which projection? | none | `F → F − (F·n) n`, `M → (M·n) n`, `ω → (ω·n) n`, wind → in-plane part | none |
| Which states are integrated? | pos, vel, mass | pos, vel, mass, quat, omega (constrained) | pos, vel, mass, quat, omega |

The difference between models is therefore one small class each in `dynamics/models.py` (§11), not three sets of equations. The point mass keeps its current RHS (`make_point_rhs` → `total_force`) so its results stay **bit-identical** (a regression test pins that, §13); the rigid-body RHS calls the same building blocks (`Surroundings.at`, thrust magnitude, drag/axial coefficient, weight, chute, extras) through a new `total_loads` that also returns the moment.

<a id="3-2"></a>
### 3.2 State layout

```
point   (pos 3, vel 3, mass 1)                          n_state = 7     unchanged
planar  (pos 3, vel 3, mass 1, quat 4, omega 3)         n_state = 14    kind = "planar"
6dof    (pos 3, vel 3, mass 1, quat 4, omega 3)         n_state = 14    kind = "6dof"
```

- The first seven columns are the point-mass columns in every model. `march.py` indexes `pos`, `vel[2]` (v_down) and `mass` through the layout's slices instead of literal `5`/`6`, and every other column is carried, so events, landing, hold-down and parachutes need no per-model code.
- `quat` is scalar-first body→NED (`attitude.py` convention). `omega` is in body axes.
- Planar keeps full 3D vectors: the plane is a constraint (eci-frames §6.3), not a set of dropped components. Its `quat` stays a rotation about `n` composed with the in-plane reference attitude; its `omega` stays parallel to body `y` = `n`. A 9-column planar layout was considered and rejected (§16).
- `types/state.py`: `planar_state()` and `sixdof_state()` are rewritten to the layout above (the placeholders' "do not extend" note is lifted by this stage). `Trajectory` accessors keep working (`pos`, `vel`, `mass` fields); add `attitude`, `body_rate` accessors and `axis_elevation/azimuth` from `quat` for rigid-body runs.
- Schema: a stored rigid-body trajectory has 14 columns; point stays 7. `CURRENT_SCHEMA_VERSION` stays 2 (the point layout is unchanged; the kind is recorded in the trajectory).

<a id="3-3"></a>
### 3.3 Body loads

New `dynamics/loads.py`, shared by the rigid-body models:

```python
@dataclass(frozen=True)
class BodyAxes:          # (N, ...) per member
    R: np.ndarray        # (N, 3, 3) body -> NED
    # x_b = R[:, :, 0], y_b = R[:, :, 1], z_b = R[:, :, 2]

@dataclass(frozen=True)
class FlowAngles:        # from v_rel in body axes (u, v, w)
    alpha: np.ndarray    # atan2(w, u)
    beta: np.ndarray     # asin(v / |v_rel|)
    alpha_t: np.ndarray  # total angle of attack, atan2(sqrt(v²+w²), u)  >= 0
    phi: np.ndarray      # windward meridian, atan2(v, w)

@dataclass(frozen=True)
class LoadsBreakdown:    # every term kept, for logs and tests
    force_ned: np.ndarray        # (N, 3) total, incl. weight
    moment_body: np.ndarray      # (N, 3) about the CG, body axes
    terms: dict[str, Loads]      # "thrust", "axial", "normal", "damping", "roll", "jet", "chute", "weight", "<actuator>"

def total_loads(sources, rigid: RigidBodyModels, t, step, y, axes, chute_cd_area) -> LoadsBreakdown
```

- `RigidBodyModels` bundles what only a rigid body needs: `MassProperties` (§4.5), `LiftingAero` (§4.4), damping coefficients, thrust geometry (§4.6) and the actuators with moments.
- Actuators: `Actuator.loads(VehicleState, state) -> Loads` is called with `attitude`, `rate`, `alpha` now filled. The point-mass wrapper (`point_mass_force`) stays; a new `rigid_body_loads(actuator)` adds both force and moment. An actuator with its own state (reaction wheels) needs its state integrated with the body: rigid-body layouts append the actuator state columns after `omega` (`n_state = 14 + m`), exactly as `simulations/rotation.py` does today.
- `ExtraForce` callables stay valid for rigid bodies (force only, applied at the CG).

<a id="3-4"></a>
### 3.4 Dynamics strategy

```python
class Dynamics(Protocol):
    layout: State
    def free_rhs(self, sources, mass_flow_rate, rail_direction, chute_cd_area) -> StepRHS
    def on_rail_state(self, r_rail, rail_direction) -> np.ndarray    # (s, ṡ, m) -> full y
    def after_step(self, y) -> np.ndarray      # normalise quat; re-apply the planar constraint
    def at_rest(self, y_touchdown) -> np.ndarray   # landed: pos on ground, vel 0, omega 0, quat held
    def body_axes(self, t, y, rail_direction, on_rail) -> BodyAxes  # for sensors, logs, actuators
    def canopy_open(self, y) -> np.ndarray     # what happens to attitude states under a canopy (§5.3)
```

- `march.py` receives a `Dynamics` instead of building `make_point_rhs` itself (`FlightModels` gains a `dynamics` field; `free`/`rail` delegate to it).
- The rail RHS (`make_rail_rhs`) is reused unchanged: on the rail every model has one degree of freedom and the rocket axis is the rail; only `on_rail_state` differs (rigid bodies get `quat = q_rail`, `omega = 0`).
- `after_step` runs after each accepted RK4 step and after a bisected sub-step, never inside RK4 stages.

<a id="4-equations"></a>
## 4. Equations

Conventions (unchanged from `conventions.tex` and `attitude.py`): NED fixed at the pad, flat Earth; body axes `x_b` forward along the rocket (towards the nose), `y_b` right, `z_b` down for a level rocket; `R = R(q)` turns body components into NED (`v_ned = R v_b`); stations `x_s` are metres **aft of the nose tip**, so the vector from the CG to a station is `r_s = (x_cg − x_s) e_x` in body axes. Labels in brackets are the LaTeX labels to add (`dev/docs/latex/`), cited by `Implements:` in the code.

<a id="4-1"></a>
### 4.1 Kinematics and translation — `[eq:flight:m3]` (exists)

```
ṗ = v                      m v̇ = F_ned                ṁ = −ṁ_f(t)
q̇ = ½ q ⊗ (0, ω)           (dynamics/attitude.py quaternion_rate)
F_ned = m g + R (F_T^b + F_A^b + F_N^b) + F_chute + Σ F_act + Σ F_extra
```

`m v̇`, not `d(mv)/dt` (eci-frames §6.2): thrust already holds the exhaust momentum.

<a id="4-2"></a>
### 4.2 Flow angles — `[eq:aero:flow-angles]`

```
v_rel   = v − v_air                         (NED)
(u,v,w) = R^T v_rel                         (body)
α   = atan2(w, u)      β = asin(v / |v_rel|)
α_t = atan2(√(v² + w²), u) ∈ [0, π]         φ = atan2(v, w)
ê_⊥ = (0, v, w) / √(v² + w²)                (crossflow direction; 0 when v = w = 0)
```

Same as `analysis/projection.tex` §"Angle of attack". `|v_rel| < REST_SPEED_EPS` → all angles 0 and no aero load.

<a id="4-3"></a>
### 4.3 Aerodynamic loads — `[eq:aero:axial]`, `[eq:aero:normal-force]`, `[eq:aero:normal-moment]`, `[eq:aero:damping]`, `[eq:aero:roll]`

```
q̄ = ½ ρ |v_rel|²,   S = A_ref,   d = d_ref
F_A^b = − q̄ S C_A(Ma, α_t) e_x                     C_A := C_D0(Ma)  (the body drag model of today, α_t correction: §15 D5)
F_N^b = − q̄ S C_N(Ma, α_t) ê_⊥                     C_N := C_Nα(Ma) · α_t   (small-angle, linear)
M_N^b = r_cp × F_N^b,     r_cp = (x_cg − x_cp(Ma)) e_x
M_damp^b = q̄ S d · (d / 2|v_rel|) · (C_lp p, C_mq q, C_mq r)      (C_nr = C_mq by symmetry)
M_roll^b = q̄ S d · C_l0 e_x                         (fin cant / roll forcing; C_l0 = 0 unless given)
```

Sign check (test it): CP aft of CG (`x_cp > x_cg`) and `α > 0` give `M_N,y < 0` (nose down), i.e. restoring. `C_mq < 0`, `C_lp < 0` damp.

- **The point mass is the limit** `x_b = v̂_rel`: then `α_t = 0`, `F_N = 0`, `F_A = −q̄ S C_D0 v̂_rel` = today's drag exactly.
- `C_N = C_Nα α_t` is valid for small α_t (≲ 10°). Galejs body lift and `sin α / α` terms stay out (as in `normal_force.py`).
- Air-brake force from `AirbrakeActuator` stays along `−v̂_rel` (its current contract); its moment is zero until a brake model with moment exists (architecture-control J).

<a id="4-4"></a>
### 4.4 Normal-force data — the `LiftingAero` contract (L1, `models/aerodynamics/lifting.py`)

```python
class LiftingAero(Protocol):
    def normal_slope(self, mach: np.ndarray) -> tuple[np.ndarray, np.ndarray]:   # (C_Nα per rad, x_cp m aft of nose)
```

| Adapter | Source | Range |
|---|---|---|
| `buildup` | `normal_force_coefficients(geometry, mach)` (`c_z_alpha`, `x_cp`) | Ma ≤ 1; above, `ModelError` unless a table is given (§15 D4) |
| `table` | user `mach[]`, `c_n_alpha[]`, `x_cp[]` (`np.interp`, ends held) | as given |

The existing `AeroModel.coefficients().lift` is **not** used for moments: its meaning differs between `linearized` (`C_Zα·α`) and `tabulated` (`cz(Ma)`). A separate, explicit contract avoids reinterpreting either. Damping and roll coefficients are scenario inputs (§10), not computed; an optional estimator from geometry (Barrowman / Niskanen 2013 §3.3 pitch-damping approximation) can come later as a clearly labelled helper (§17 Q4).

<a id="4-5"></a>
### 4.5 Mass properties from the mass state — `[eq:mass:cg-of-mass]`, `[eq:mass:inertia-of-mass]`

The propellant left follows from the integrated mass, so CG and inertia agree with whichever burn model runs (`constant-rate` or `thrust-curve`):

```
m_p   = clip(m − m_dry, 0, m_p0)
x_cg  = (m_dry x_dry + m_p x_p) / (m_dry + m_p)                       (x_dry = rocket.cg_dry, x_p = motor.propellant_station)
I_p   = (m_p / m_p0) · I_p0                                           (I_p0 = propellant inertia at ignition about its own CG, §15 D3)
I     = inertia_tensor(m_dry, m_p, I_dry, I_p, d = (x_dry − x_p) e_x)  (models/mass/inertia.py, exists)
```

`I_dry = diag(roll, pitch, yaw)` about the dry CG (`rocket.inertia_dry`). Products of inertia are zero (axisymmetric). `centre_of_mass.py` (time-based) stays for its diagnostic use; the flight uses `MassProperties.at(mass)` (new, `models/mass/properties.py`).

<a id="4-6"></a>
### 4.6 Thrust geometry — `[eq:thrust:misalignment]`, `[eq:flight:jet-damping]`

```
x_t^b = (cos ε, sin ε cos η, sin ε sin η)          ε = misalignment angle, η = its azimuth in the body y–z plane
F_T^b = T(t) x_t^b
M_T^b = r_n × F_T^b,    r_n = (x_cg − x_n, y_n, z_n)          x_n = motor.nozzle_station (default geometry.total_length), y_n, z_n radial offset (default 0)
M_jet^b = − ṁ_f (x_n − x_cg)² (0, q, r)                       jet damping, roll part neglected
```

Variable mass: use `I(t) ω̇`, **not** `d(Iω)/dt`; the `İω` term is not a real moment, while jet damping is (Eke & Mao 2002; Thomson — from memory, verify, §18). Same logic as `m v̇` for translation. Jet damping is on by default and can be switched off (§17 Q5).

<a id="4-7"></a>
### 4.7 Rotation — `[eq:flight:m3]` (exists), `[eq:flight:rigid-loads]`

```
I ω̇ = M_T + M_N + M_damp + M_roll + M_jet + Σ M_act − ω × (I ω)
```

`dynamics/rotational.py::rigid_body_rates` already computes this for a given `I` and `M`; it gets the `(N, 3, 3)` batched form (one `I` per member).

<a id="4-8"></a>
### 4.8 Planar constraint — `[eq:flight:m2]` (exists), `[eq:flight:planar-constraint]`

`n` is a unit horizontal normal of the vertical plane. Reference attitude: `y_b = n`, `x_b` in the plane.

```
v_air → v_air − (v_air · n) n                      (wind in the plane only; the dropped part is logged)
F_ned → F_ned − (F_ned · n) n                       (safeguard; logged residual ~ round-off when wind is projected)
ω_b → (ω_b · e_y) e_y,     M_b → (M_b · e_y) e_y   ⇒   I_yy ω̇_y = M_y      (gyroscopic term vanishes)
```

`after_step` re-projects `q` onto the plane: take `x_b = R e_x`, remove its `n` part, rebuild `R = [x_b, n, x_b × n]`. With wind and thrust in the plane and no roll, the 6DOF model gives the same path as this one (the `\simtodo` in `flight.tex`; test §13). For a planar *simulation*, `n` is the rail plane: `n = (−sin ψ_r, cos ψ_r, 0)`.

<a id="4-9"></a>
### 4.9 Rail and rail exit — `[eq:rail:attitude]`

On the rail all models integrate `(s, ṡ, m)` (unchanged `make_rail_rhs`); the moment is carried by the rail. Rigid bodies attach

```
q = q_rail:   x_b = ê_rail,   y_b = (−sin ψ_r, cos ψ_r, 0),   z_b = x_b × y_b        ω = 0
```

At rail exit the full state is continuous: `(pos, vel, m)` from the rail state, `q = q_rail`, `ω = 0`. Tip-off (the rotation while the aft lug is still on the rail) is not modelled (§16).

<a id="4-10"></a>
### 4.10 Attitude of the point mass, for sensors — `[eq:flight:zero-roll-frame]`, `[eq:flight:zero-roll-rate]`

The point mass has no attitude state; sensors need one. Define the **zero-roll frame**:

```
x_b = v̂_rel  (ê_rail on the rail or at rest)
y_b = (e_D × x_b) / |e_D × x_b|      (fallback when |e_D × x_b| < 1e-6: (−sin ψ_r, cos ψ_r, 0))
z_b = x_b × y_b
ẋ_b = (I − x_b x_bᵀ) a_rel / |v_rel|,     a_rel = v̇   (dv_air/dt neglected)
ω_b = ( ((e_D × ẋ_b) · z_b) / |e_D × x_b| ,   −ẋ_b · z_b ,   ẋ_b · y_b )
```

Derivation: `ẋ = ω × x` gives `ω_y = −ẋ·z`, `ω_z = ẋ·y`; `ω_x = ẏ·z` with `y = c/|c|`, `c = e_D × x`. Limits to state: the turn into the wind at rail exit is instantaneous for the point mass, so its gyro reads a spike there; the roll rate is undefined in vertical flight and reads 0.

<a id="5-runtime"></a>
## 5. Planar 3DOF and 6DOF: run-time behaviour

<a id="5-1"></a>
### 5.1 Selecting a model

`run_flight_from_scenario` builds `Dynamics` from `scenario.dynamics` (`dynamics/models.py::dynamics_from_scenario` lives in `simulations/scenario_models.py`, L3, since it reads config):

- `"point"` → `PointMass()` (today's path, bit-identical).
- `"planar"` → `Planar(n = rail plane)`; requires `[rocket.rigid_body]` (§10).
- `"6dof"` → `SixDof()`; requires `[rocket.rigid_body]` incl. roll damping.

A missing input is a `ConfigError` naming the key, raised at validation time (`Scenario` model validator: `dynamics != "point"` ⇒ the block exists).

<a id="5-2"></a>
### 5.2 Step loop changes (`simulations/march.py`)

- Index through `layout.slices` (`pos`, `vel`, `mass`); `rest`/`_held` copy the extra columns (`quat` held, `omega` zeroed).
- After every RK4 step and bisected sub-step: `y = dynamics.after_step(y)` (normalise `quat`, re-apply the planar constraint).
- `StepStart` gains `rates()` → full `dy/dt` `(N, n_state)` (acceleration and `ω̇` for the IMU lever arm, §7.2); `acceleration()` stays as `rates()[:, vel]`.
- `run_flight` takes `dynamics: Dynamics = PointMass()`; `y0` has `dynamics.layout.n_state` columns; the trajectory gets `layout = dynamics.layout`.

<a id="5-3"></a>
### 5.3 Under a canopy

A rigid body under a parachute is a two-body problem (rocket + canopy + riser) this stage does not model. When the first canopy of a member opens, its `Dynamics.canopy_open` switches that member to point-mass behaviour: `ω = 0`, `quat` follows the zero-roll frame of `v_rel`, no moment equation. The switch is logged as an event (`attitude_released`). Descent is a point mass in every model, as today (§17 Q6).

<a id="5-4"></a>
### 5.4 Step size

RK4 on the pitch oscillation needs `ω_n Δt` small, with

```
ω_n² ≈ q̄ S C_Nα (x_cp − x_cg) / I_yy          (static stability, analysis/stability.tex)
```

`run_flight` computes the largest `ω_n` over the burn and coast envelope (max q̄ estimate from a point-mass pre-run is too costly; use the running value at each step) and raises `ModelError` if `ω_n Δt > 0.3` at any step (accuracy ~1e-4 per cycle for RK4 at that ratio; stability limit is 2.8). Typical small rocket: `ω_n` 30–100 rad/s near max q̄ → `max_step` ≤ 3–10 ms. The roll mode is not stiff (no restoring moment). Statically unstable vehicles (`x_cp < x_cg` at rail exit) get a warning, not an error: the user may study them.

<a id="5-5"></a>
### 5.5 Outputs

`Trajectory.aux` for rigid bodies adds per sample: `alpha`, `beta`, `alpha_total`, `mach`, `x_cg`, `x_cp`, `static_margin`, `pitch_moment`, and for planar `crosswind_dropped` and `out_of_plane_force` (what the constraint removed). `axis_elevation/azimuth` come from `quat`. `flight_history.py` reads the same loads breakdown, so there is one formula for each term.

<a id="6-reduction"></a>
## 6. Reducing 6DOF to planar (part B)

<a id="6-1"></a>
### 6.1 The problem, stated precisely

Given a full state `X(t_r) = (p, v, q, ω, m)` at any time `t_r` (truth in a simulation, or the EKF estimate in flight) and a **wind hint** `w(h)` (a profile, one vector, or nothing), build a planar start `(y_p, n, w_p(h))` so that a planar model started there predicts the 3D apogee (and, secondarily, the trajectory) with an error that is small and **bounded by a known expression**. The user's controller calls this repeatedly (report Fig. 11), so the method must be cheap, stateless and defined at every point of the climb.

Three facts decide the method (literature in §18, from memory — verify before citing in the report):

1. **Altitude does not depend on the choice of vertical plane.** `h`, `v_D` are kept exactly by any vertical plane. Only the horizontal velocity and the wind are at stake.
2. **Galilean invariance** (Etkin 1972; Stevens, Lewis & Johnson 2016, flat-Earth equations): in a *uniform* horizontal wind the air mass is an inertial frame. In it the wind vanishes, gravity is unchanged, and the altitude is the same. For a point mass all forces (thrust along `x_b = v̂_rel`, drag along `−v̂_rel`, weight) lie in the vertical plane that contains `v_rel`, so `v_rel` never leaves it. **A point mass in uniform wind moves exactly in the vertical plane of its air-relative velocity.** The ground track is that motion plus `w (t − t_r)`.
3. **Pitch/yaw decoupling** (Etkin & Reid 1996; Murphy 1963; Zipfel 2014): for an axisymmetric rocket (≥ 3 equal fins) at small angles and small roll rate, the pitch plane and the yaw plane obey identical, uncoupled linear equations. The out-of-plane angle `β` and rate `r` form their own damped mode; they act on the in-plane motion only at second order (through `α_t²` in the axial force, and the gyroscopic term `p I_xx / I_yy`, ~1–2 % of `p` for a slender rocket).

<a id="6-2"></a>
### 6.2 Candidate methods

| ID | Method | Plane | Wind in the prediction | Attitude | Exact when | First error term |
|---|---|---|---|---|---|---|
| R1 | Fixed launch plane | rail azimuth, fixed | in-plane part | project on plane | no wind, no out-of-plane forcing | sideways ground speed lost: `O(v_⊥/V)` in speed, grows with drift |
| R2 | Ground-velocity plane, recomputed each call (**the report's method**) | vertical plane of `v_h` (ground) | in-plane part, or none | project | no wind | uniform crosswind `w_⊥` is lost from the airspeed: drag error `≈ (w_⊥/V)²` (relative, second order); with **no** wind at all in the prediction: head/tail wind error `O(w_∥/V)` (first order) |
| R3 | **Air-relative plane (air-mass frame)** | vertical plane of `v_rel,h = (v − w(h_r))_h` | in-plane part of the hint profile `w(h)`; uniform wind ⇒ exact | project, drop `β`; diagnostics returned | point mass + uniform wind (exact); rigid body: to first order | shear/veer only: `Δw_⊥(h) = w_⊥(h) − w_⊥(h_r)` gives drag error `≤ (Δw_⊥/V)²`; rigid body adds the dropped lateral mode (second order) |
| R4 | R3 + lateral states kept (`v_⊥,rel`, `β`, `r` as a decoupled linear mode, "pseudo-5DOF") | as R3 | full | in-plane + lateral linear | as R3, plus shear to first order | third order; costs as much code as the 6DOF it replaces |
| R5 | No reduction of translation: 3D point mass predictor | — | full 3D | `x_b = v̂_rel` | point mass, any wind | none from the reduction (model error only) |

Notes:

- With **no wind hint**, R3 is exactly R2: R3 is a strict generalisation of the user's method, not a different one.
- In this library the 3D point mass and planar cost the same per step (all vectors are 3D; planar and 6DOF share 14 columns). So reduction buys **fewer inputs** (no roll data, no `I_xx`, no `C_lp`) and a simpler controller model, not run time. R5 is therefore free for a point-mass predictor; a reduction is needed when the predictor is the planar 3DOF or the user's own 2D code.
- "Keep crosswind as a disturbance" (one option the user listed) is R4 in its consistent form; as a scalar correction alone (`|v_rel| = √(V_∥² + w_⊥²)` in drag only) it fixes R2's airspeed but gives a drag direction that is not along the planar `v_rel`, so it is not a planar model any more. Rejected (§16).

<a id="6-3"></a>
### 6.3 Recommended: R3, with its formulas — `[eq:projection:air-plane]`, `[eq:projection:attitude]`

```
w_r  = w(h_r)                       wind hint at the current altitude (0 if none)
v_rel = v − w_r
e_p  = unit((v_rel,N, v_rel,E, 0))   fallback when |v_rel,h| < 0.1 m/s: unit horizontal part of x_b; then the rail azimuth
n    = (−e_p,E, e_p,N, 0)            plane normal  (= e_D × e_p)

position:  p_p = p                                   (the plane passes through the current position)
velocity:  v_p = (v · e_p) e_p + v_D e_D             drops v · n = w_r · n   (crosswind drift of the ground track only)
wind:      w_p(h) = (w(h) · e_p) e_p                 drops w(h) · n
⇒ v_p − w_p(h_r) = v_rel  exactly                    (airspeed, Mach, q̄, α in the plane: all exact at t_r)

attitude:  x_p = unit(x_b − (x_b · n) n),   R_p = [x_p, n, x_p × n],   q_p = quat(R_p)
rate:      ω_p = ((R ω_b) · n) e_y
mass:      m_p = m     (x_cg, I follow from m, §4.5; motor time = t_r)
```

Returned diagnostics (`ReductionReport`, so the user can watch validity in flight): dropped ground crosswind `w_r · n`, dropped sideslip `β_drop = asin(x_b · n)`, dropped yaw-out-of-plane rate `(R ω_b) · (x_p × n)`, roll rate `p`, and the bound `ε_D = (max_h |w_⊥(h) − w_⊥(h_r)| / V_min)²` evaluated over the hint profile between `h_r` and the point-mass apogee estimate `h_r + v_up²/2g`.

Attitude alternative considered: rotate the axis so that the in-plane `α` equals the total `α_t` (keeps the normal-force magnitude). It overstates the in-plane lift and pitch moment by the dropped yaw part; rejected (§16).

Where the wind hint comes from is the user's choice in his controller (§17 Q2): the scenario's wind model (truth — only for testing the reduction itself), a forecast profile, zero (= R2), or an attitude-based estimate after burnout, `w ≈ v − (v_D / x_b,D) x_b` (valid once the pitch oscillation has damped, `α ≈ 0`, and away from horizontal flight) — offered as a small helper `wind_from_attitude` in the same module.

<a id="6-4"></a>
### 6.4 Starting a planar run mid-flight

`reduce(...)` returns a `PlanarStart(y0 (1, 14), plane_normal, air_velocity, t0, report)`; `run_flight(..., dynamics=Planar(plane_normal), y0=..., t_grid starting at t0, rail_length=None, air_velocity=...)` runs it. Needed small changes: `run_flight` accepts `t_grid[0] ≠ 0` (thrust and mass flow are already functions of `t`), and an optional `stop_at="apogee"` that ends the march at the apogee event (generic; the apogee predictor itself stays in `simulation-3`, §17 Q7). A member that does not start on the pad is already free from the start (`starts_on_rail`).

<a id="6-5"></a>
### 6.5 Quantifying the error

Validation suite `tests/validation/test_reduction.py` (marker `validation`, outside the default run), driven by a table of cases; it writes a CSV/markdown summary to `temporary/` for the report.

- **Truth:** 6DOF run of the same rocket, brakes closed (or at a fixed extension, instantaneous).
- **Prediction:** at reduction times `t_r ∈ {rail exit + 0.5 s, burnout, burnout + 1, 2, 4, 8 s, …, t_apogee − 2 s}`, reduce with R1, R2, R3 and run (a) the planar 3DOF, (b) the planar point mass, (c) R5 (3D point mass), each to apogee.
- **Metric:** `e_h(t_r) = h_apogee,pred − h_apogee,6DOF` (m), `e_t` (s), and the ground-range error. To separate reduction error from model error, also run (d) the 6DOF predictor from the unreduced state: `e_reduction = (a) − (d)`.
- **Cases:** (1) no wind, rail in a vertical plane, no roll, no misalignment; (2) no wind with roll forcing and out-of-plane misalignment; (3) uniform crosswind 2, 5, 10 m/s; (4) uniform head/tail wind; (5) power-law profile with 30° veer; (6) Monte Carlo over the scenario's dispersion (distribution of `e_h` per method).
- **Pass criteria (unit-level, in the default run, `tests/unit/simulations/test_reduction.py`):** case (1): every method reproduces the 6DOF apogee to `1e-6` relative (identity); reduce∘reduce = reduce; reducing a planar state returns it unchanged; point mass + uniform wind: R3 reproduces the 3D point-mass apogee to integrator tolerance while R2 does not; R3's error under shear stays below the `ε_D` bound times the drag share of the deceleration. The rest is reported, not asserted.

Expected size (to be confirmed by the suite, not a claim): for a few m/s of crosswind the plane choice moves the apogee by well under a metre after burnout; the in-plane wind knowledge and the drag model dominate. This is the honest answer to "which plane": it matters little for apogee once the wind is handled in the air-relative frame, and R3 is the version whose error can be bounded.

<a id="7-sensors"></a>
## 7. Sensors (part C)

<a id="7-1"></a>
### 7.1 Split of responsibilities

| Layer | Module | Does |
|---|---|---|
| L0 | `config/avionics.py` | Specs: `InertialSensorSpec`, `BarometerSpec`, `GpsSpec`, `MagnetometerSpec`, `ImuSpec` (accel + gyro + station), `AvionicsSpec` (all + EKF tuning, §10). |
| L1 | `models/sensors/inertial.py`, `barometer.py`, `gps.py`, `magnetometer.py` | Pure error models: true value in, reading out; each owns its RNG and its own error states (bias drift, lag). |
| L1 | `models/sensors/quantities.py` (extend) | Pure truth helpers: `specific_force_body`, `lever_arm_acceleration`, `field_in_body`. |
| L3 | `simulations/avionics/sensing.py` | `Sensing`: the **only** code that reads the true state (`StepStart`, `Dynamics.body_axes`, `MassProperties`), for any of the three models. |

`NoisySensor`, `SensorSpec` and `VerticalSensing` stay as they are (the vertical loop keeps working).

<a id="7-2"></a>
### 7.2 True values — `[eq:sensors:imu-truth]`

```
f_b   = R^T (a − g) + ω̇ × r_imu + ω × (ω × r_imu)       accelerometer, at the IMU
ω_b   = ω                                                gyro
r_imu = (x_cg − x_imu, y_imu, z_imu)                     body, CG → IMU; x_cg from the mass state (moves during the burn)
a, ω̇  = StepStart.rates()                                the flight's own derivatives at the sample
```

For the point mass `R`, `ω` come from the zero-roll frame (§4.10) and `ω̇ = 0` (not defined; the lever-arm term is then only centripetal). On the rail and held on the pad: `a` is the rail acceleration, `ω = 0`.

<a id="7-3"></a>
### 7.3 Inertial sensor error model — `[eq:sensors:inertial]`, `[eq:sensors:gauss-markov]`

Per triad (accelerometer, gyro), drawn **once** when the sensor is built (turn-on):

```
b_0 = bias + bias_std · n          S = diag(scale_factor_std · n)          M = skew-free misalignment, off-diagonal misalignment_std · n
T   = I + S + M
```

Per reading at period `Δt`:

```
b_gm ← e^{−Δt/τ} b_gm + σ_gm √(1 − e^{−2Δt/τ}) n           bias instability as first-order Gauss–Markov (exact discretisation)
b_rw ← b_rw + K √Δt n                                       rate random walk
σ_w  = N / √Δt  (+ N_burn / √Δt while the motor burns)      white noise from the noise density (averaging-sensor convention)
y    = clip( quantise( T x + b_0 + b_gm + b_rw + σ_w n , resolution ), −range, +range )
```

- Inputs are in the datasheet's units converted once in the spec (`µg/√Hz` → `m/s²/√Hz`, `°/s/√Hz` → `rad/s/√Hz`). The spec stores SI.
- `σ_gm`, `τ` are given directly. Turning a datasheet "bias instability" (an Allan-deviation floor) into them is a calibration step the user does and documents (`sensors.tex`); the code does not guess a conversion factor.
- `N/√Δt` is the convention in which the sampled noise, integrated by the filter, gives the velocity/angle random walk `N²Δt` per step, so the EKF's `Q` (§8.3) matches the simulated sensor by construction. A sensor whose datasheet gives an rms noise at a bandwidth is converted by the user with the stated formula.
- Saturation is per axis; a saturated reading is flagged in the log (the EKF sees the clipped value, as a real one would).

<a id="7-4"></a>
### 7.4 Barometer — `[eq:sensors:baro]`

```
p_true = atmosphere.state(altitude).ambient_pressure                        (the scenario's atmosphere, not ISA)
p_port = p_true + C_p,port(Ma) · q̄                                          port error; table input, default none
p_lag  ← p_lag + (1 − e^{−Δt/τ_b}) (p_port − p_lag)                         first-order lag, τ_b = 0 ⇒ none
y      = clip( quantise( p_lag + bias + b_rw + σ_p n ) )
```

`C_p,port(Ma)` is a user table (static-port position effect, large near Ma 1); no default curve is invented. The filter converts pressure to height with ISA (`pressure_height.py`), so a non-ISA day atmosphere shows up as a height error that grows with altitude — the optional baro-bias state (§8) is for that.

<a id="7-5"></a>
### 7.5 GPS — `[eq:sensors:gps]`

```
p_ant = p + R r_ant,         v_ant = v + R (ω × r_ant)        r_ant: CG → antenna (body)
e_p  ← e^{−Δt/τ_p} e_p + σ_p,gm √(1 − e^{−2Δt/τ_p}) n          correlated position error (optional), per axis, horizontal and vertical σ separate
y_p  = p_ant + e_p + diag(σ_h, σ_h, σ_v) n,      y_v = v_ant + σ_vel n
valid = |f| ≤ a_max  and  |v| ≤ v_max  and  t ≥ t_lost + t_reacquire
```

- Rate and **latency** through the task (`Task.latency`): the fix is of the state at the task start and reaches the filter `latency` later, carrying its time of validity. GPS output is pipelined, so `Task` gains `pipelined: bool` (a start is not skipped while an earlier one is in flight; §11).
- Loss: above `a_max` (default from the spec, e.g. MAX-M10S "≤ 4 g" as the user's table states) or `v_max`, no fix; after the condition clears, none for `t_reacquire`. A missing fix is not an update.
- Output is NED relative to the pad (flat Earth); no geodetic conversion.

<a id="7-6"></a>
### 7.6 Magnetometer — `[eq:sensors:mag]`

```
m_ned = B (cos I cos D, cos I sin D, sin I)          site inputs: total field B (µT), inclination I, declination D (no WMM model)
y     = (I + S_soft) R^T m_ned + b_hard + b_burn + σ_m n
```

`b_hard`, `S_soft` are the residuals after the user's calibration (drawn once from their std); `b_burn` is an optional extra bias while the motor burns (currents, igniter).

<a id="7-7"></a>
### 7.7 Reproducibility and Monte Carlo

- Each sensor has its own stream `sensor_rng(seed, name)` with names `imu.accelerometer`, `imu.gyro`, `barometer`, `gps`, `magnetometer` (existing names `accelerometer`, `barometer` of the vertical loop stay). Adding a sensor does not change the others. Draws happen per reading, never per integration step, so `max_step` does not change the noise.
- Every spec field is a plain number in the scenario, so `[dispersion.fields]` can vary it (`"avionics.imu.accelerometer.noise_density" = { scale_normal = [0.2] }`). Turn-on errors are drawn from the per-sample seed, so a Monte Carlo study already disperses them.

<a id="8-ekf"></a>
## 8. Error-state EKF (part D)

<a id="8-1"></a>
### 8.1 States

```
nominal  x = (p, v, q, b_a, b_g [, b_h])      p, v of the IMU point in NED; q body → NED; b_h baro height bias (optional)
error   δx = (δp, δv, δθ, δb_a, δb_g [, δb_h])   15 (16) components;   q_true = q ⊗ Exp(δθ)   (local, body-frame error)
```

The filter navigates the **IMU point**, so it needs no CG(t) model; `to_cg(estimate, r_imu)` applies the report's eq. 9.1.1 when the user wants the CG. The existing `VerticalFilter` stays untouched; `as_vertical_estimate(nav)` turns an EKF estimate into a `VerticalEstimate` so the library's existing loop parts can consume it.

<a id="8-2"></a>
### 8.2 Prediction at the IMU rate — `[eq:estimation:ekf-predict]`, `[eq:estimation:ekf-error]`

With readings `f̃, ω̃` held over `[t_k, t_k + Δt]`:

```
ω̂ = ω̃ − b_g,   f̂ = f̃ − b_a,   a = R f̂ + g(h)
p ← p + v Δt + ½ a Δt²
v ← v + a Δt
q ← q ⊗ Exp(ω̂ Δt),   Exp(φ) = (cos(|φ|/2), sin(|φ|/2) φ/|φ|)
b ← b

F = I + A Δt,   A:
  δṗ  = δv
  δv̇  = −R [f̂]× δθ − R δb_a
  δθ̇  = −[ω̂]× δθ − δb_g                (discrete: δθ ← Exp(ω̂Δt)^T δθ − δb_g Δt)
  δḃ  = 0 (+ noise)
P ← F P Fᵀ + Q
```

`g(h)` is the scenario's gravity magnitude at the estimated altitude, along Down (known physics, not a sensor).

<a id="8-3"></a>
### 8.3 Process noise from the sensor specs — `[eq:estimation:ekf-q]`

```
Q_δv  = N_a² Δt I          Q_δθ = N_g² Δt I                               (white noise → random walk, matches §7.3)
Q_δba = (K_a² + 2 σ_gm,a² / τ_a) Δt I,   Q_δbg = (K_g² + 2 σ_gm,g² / τ_g) Δt I    (GM bias approximated by a random walk of the same PSD)
Q_δbh = σ_bh,rw² Δt
Q ← diag(q_scale) ⊙ Q      user multipliers (default 1); during the burn N → √(N² + N_burn²)
```

Errors the filter does not estimate (scale factor, misalignment, quantisation) are covered by the multipliers; that is a tuning choice the user makes on simulated and then recorded flights (report §9.1.2).

<a id="8-4"></a>
### 8.4 Updates — `[eq:estimation:ekf-update]`, `[eq:estimation:gate]`

| Sensor | `z` | `h(x)` | Non-zero blocks of `H` | `R` |
|---|---|---|---|---|
| Baro | `isa_height(p̃) − isa_height(p_pad)` | `−p_D (+ b_h)` | `δp_D: −1` (`δb_h: 1`) | `height_std(p̃, σ_p)² + (τ_b v̂_D)²` (lag) |
| GPS position | `ỹ_p` | `p + R l` | `δp: I`, `δθ: −R [l]×` | `diag(σ_h², σ_h², σ_v²) + σ_p,gm²` |
| GPS velocity | `ỹ_v` | `v + R (ω̂ × l)` | `δv: I`, `δθ: −R [ω̂ × l]×`, `δb_g: R [l]×` | `σ_vel² I` |
| Magnetometer | `m̃` (calibrated) | `R^T m_ned` | `δθ: [R^T m_ned]×` | `σ_m² I` (+ residual calibration²) |
| Zero velocity (pad) | `0` | `v` | `δv: I` | `σ_zupt² I` |

`l = r_ant − r_imu` (IMU → antenna, body). Every `H` is checked against finite differences of `h` in the tests.

Update step (one function, `estimation/kalman.py::gated_update`, new):

```
ν = z − h(x̂),  S = H P Hᵀ + R,  d² = νᵀ S⁻¹ ν
reject if d² > χ²_dof(1 − p_gate)                           (p_gate default 1e-3; counted and logged)
K = P Hᵀ S⁻¹,   δx = K ν,   P ← (I − K H) P (I − K H)ᵀ + K R Kᵀ     (Joseph form, as today)
inject:  p += δp, v += δv, q ← q ⊗ Exp(δθ) (normalised), b += δb
reset:   P ← G P Gᵀ,  G = blockdiag(I, I, I − [½ δθ]×, I, I)   (Solà 2017 §7.2)
symmetrise P
```

**Delayed GPS fixes** (Larsen et al. 1998 style replay): the filter keeps a ring buffer of `(t, nominal, P, IMU reading)` covering the largest latency. A fix valid at `t_v` rolls the filter back to `t_v`, updates, and re-runs the stored IMU predictions to now. Exact for the linearised filter; costs `latency × IMU rate` predictions per fix (e.g. 5). The simpler "use it as if current" makes an error of `v · latency` (10 m at 200 m/s and 50 ms), which is why replay is recommended (§15 D7).

<a id="8-5"></a>
### 8.5 Pad alignment — `[eq:estimation:triad]`

Averaging `N_pad` readings at rest (accelerometer `f̄`, magnetometer `m̄`, gyro `ω̄`):

```
b_g,0 = ω̄                                         (Earth rate neglected: flat Earth, ~7e-5 rad/s, below the gyro noise of the user's IMU)
TRIAD, gravity primary:   t1 = unit(f̄),  t2 = unit(f̄ × m̄),  t3 = t1 × t2           body
                          T1 = (0, 0, −1), T2 = unit(T1 × m_ned), T3 = T1 × T2       NED   (f at rest points up)
R_0 = [T1 T2 T3] [t1 t2 t3]ᵀ,      q_0 = quat(R_0)
```

TRIAD (Shuster & Oh 1981; Markley & Crassidis 2014 §5) is used instead of the roll/pitch-from-gravity Euler formulas because a rocket on a near-vertical rail sits at the pitch singularity of those formulas. Without a magnetometer, the secondary vector is the rocket's known orientation on the rail (`avionics.pad_roll_deg`, an explicit input; the rail azimuth gives heading only for a tilted rail).

`P0`: tilt `σ ≈ √(σ_ba² + σ_a²/N_pad) / g` (accelerometer bias and tilt cannot be told apart at rest); heading from magnetometer noise and the declination uncertainty input; `b_g` from the averaging noise `N_g/√(N_pad Δt)` plus the GM std; `b_a` from `bias_std` (unobservable on the pad); `δp`, `δv` from the pad survey inputs (small, never zero, so `P` stays positive definite).

**Pad and liftoff.** Until liftoff the filter applies zero-velocity updates at the IMU rate. Liftoff is detected from the readings, never from the truth: `|f̃| > liftoff_threshold_g · g0` for `liftoff_samples` consecutive samples (defaults 2.0 g and 3 — tuning values, marked as such in the spec).

<a id="8-6"></a>
### 8.6 What the user's controllers see

```python
@dataclass(frozen=True)
class NavEstimate:
    time: float
    position: np.ndarray          # (3,) NED, IMU point
    velocity: np.ndarray          # (3,)
    attitude: np.ndarray          # (4,) q body -> NED, scalar first
    body_rate: np.ndarray         # (3,) ω̃ − b_g
    specific_force: np.ndarray    # (3,) f̃ − b_a
    accel_bias: np.ndarray; gyro_bias: np.ndarray; baro_bias: float | None
    covariance: np.ndarray        # (15|16, 15|16), error state, order as §8.1
    innovations: Mapping[str, InnovationStats]   # last ν, S, d², accepted, per sensor
    # properties: height (= −p_D), vertical_speed, std(name), euler_deg() for plots only
```

The EKF class `ErrorStateEkf` (`estimation/ekf.py`) is pure and can be driven by hand — `predict(f̃, ω̃, dt)`, `update_baro(...)`, `update_gps(...)`, `update_mag(...)`, `estimate()` — so `simulation-3` can run it inside its own loop or offline on a logged sensor stream.

<a id="9-avionics"></a>
## 9. Avionics loop inside a flight

`simulations/avionics/loop.py::Avionics` — the generalised sibling of `FlightControl` (which stays for the vertical filter):

```
IMU task (rate_imu) ──► EKF.predict           baro task ──► EKF.update_baro
GPS task (rate, latency, pipelined) ──► EKF.update_gps (replay)       mag task ──► EKF.update_mag
consumer task (optional, rate, latency): consumer(NavEstimate) -> command | None ──► actuator.command
```

- Order at equal times stays as `Scheduler` defines it (results, then sensors, then filter, then consumer).
- The **consumer** is any callable the user brings (his controllers in `simulation-3`); the library ships none. With no consumer the run just records truth, readings and estimates. The air brake is commanded instantaneously, as today.
- Actuator wiring: point mass → `point_mass_force` (force only, as now); planar/6DOF → `rigid_body_loads` (force + moment).
- Logged per sample (`Trajectory.aux`, `(1, K)` each): estimated `position`, `velocity`, `attitude` (as axis elevation/azimuth + roll), the 1σ of each error-state component, biases, NIS per sensor and acceptance, and the raw readings at their own times in a separate `SensorLog` on the result (for offline replay).
- One `Avionics` serves one flight (same rule as `FlightControl`). `run_flight_from_scenario` builds it from `[avionics]`; `[control]` keeps building `FlightControl`. Both at once is refused for now (§17 Q8).

<a id="10-config"></a>
## 10. Config surface

All additive and optional; a point-mass scenario of today validates unchanged. Required **only** when `dynamics != "point"` (validator names the missing key). No physical default is invented: every value below without a default must be given.

```toml
dynamics = "6dof"                         # "point" | "planar" | "6dof"

[rocket]
inertia_dry = { roll = 0.012, pitch = 1.5, yaw = 1.5 }   # kg m², about the dry CG; now typed (keys roll/pitch/yaw), required for planar/6dof

[rocket.rigid_body]                       # new; required for planar/6dof
c_mq = -25.0                              # pitch/yaw damping derivative (per rad), required
c_lp = -0.5                               # roll damping, required for 6dof
c_l0 = 0.0                                # roll forcing (fin cant), default 0
normal_force = "buildup"                  # "buildup" | "table"
# normal_force_table = { mach = [...], c_n_alpha = [...], x_cp = [...] }   # required above Ma 1 (§15 D4)
jet_damping = true

[motor]
propellant_inertia = { roll = 0.0004, pitch = 0.02 }     # kg m², at ignition, about the propellant CG; required for planar/6dof (§15 D3)
nozzle_station = 1.85                     # m aft of the nose tip; default geometry.total_length
misalignment = { angle_deg = 0.0, azimuth_deg = 0.0, offset_y = 0.0, offset_z = 0.0 }

[avionics]                                # new; builds the Avionics loop (§9)
pad_readings = 200
pad_roll_deg = 0.0                        # only needed without a magnetometer
liftoff_threshold_g = 2.0                 # tuning
liftoff_samples = 3                       # tuning
gate_probability = 1e-3

[avionics.imu]
station = 0.9                             # m aft of the nose tip; offsets y, z default 0
[avionics.imu.accelerometer]              # SI units
sample_rate_hz = 100
noise_density = 1.47e-3                   # m/s²/√Hz  (150 µg/√Hz, user's Table 11)
noise_density_burn = 0.0
bias = 0.0
bias_std = 0.0
gm_std = 0.0
gm_tau = 0.0                              # s; 0 = no Gauss–Markov term
rate_random_walk = 0.0
scale_factor_std = 0.0
misalignment_std = 0.0                    # rad
resolution = 0.0
range = 156.9                             # m/s² (16 g)
[avionics.imu.gyro]                       # same keys, rad/s
[avionics.barometer]
sample_rate_hz = 50
noise_std = 1.2                           # Pa (0.012 mbar)
bias = 0.0
bias_std = 0.0
lag = 0.0                                 # s
# port_error = { mach = [...], c_p = [...] }
[avionics.gps]
sample_rate_hz = 10
latency = 0.05
sigma_horizontal = 1.5
sigma_vertical = 3.0
sigma_velocity = 0.05
max_acceleration_g = 4.0
max_speed = 500.0
reacquire = 1.0
antenna = { station = 0.5, offset_y = 0.0, offset_z = 0.0 }
[avionics.magnetometer]
sample_rate_hz = 20
noise_std = 0.6                           # µT
field = { total_uT = 47.0, inclination_deg = 60.0, declination_deg = 1.0, declination_std_deg = 1.0 }
[avionics.ekf]
# baro_bias_state omitted: default None = on when a barometer is fitted (16 error states); false gives 15
q_scale = { velocity = 1.0, angle = 1.0, accel_bias = 1.0, gyro_bias = 1.0 }
replay_gps = true
```

Current `baro_bias_state` default and EKF tuning: see `dev/docs/ekf-tune-notes.md`.

The numbers above are the user's Table 11 values or placeholders for the example only; the field site values (`field.*`) are inputs per launch site. Sensor blocks are optional: a missing sensor is not simulated and its update does not run (an IMU is required for the EKF).

<a id="11-layout"></a>
## 11. Module layout

```
src/rocket_physics/
  config/
    rocket.py            CHANGED  inertia_dry typed (roll/pitch/yaw); RigidBodySpec block
    motor.py             CHANGED  propellant_inertia, nozzle_station, misalignment
    avionics.py          NEW      sensor specs, AvionicsSpec, EKF tuning
    scenario.py          CHANGED  avionics block; validator for dynamics != "point"
  types/
    state.py             CHANGED  planar/6dof layouts = (pos, vel, mass, quat, omega)
    trajectory.py        CHANGED  attitude/body_rate accessors
  models/
    aerodynamics/lifting.py      NEW  LiftingAero protocol + buildup/table adapters
    mass/properties.py           NEW  MassProperties.at(mass) -> (x_cg, I)
    sensors/inertial.py          NEW  TriadSensor (§7.3)
    sensors/barometer.py         NEW
    sensors/gps.py               NEW
    sensors/magnetometer.py      NEW
    sensors/quantities.py        CHANGED  body-frame truth helpers, lever arm
  dynamics/
    loads.py             NEW      BodyAxes, FlowAngles, total_loads (§3.3, §4.3, §4.6)
    models.py            NEW      Dynamics protocol; PointMass, Planar, SixDof (§3.4)
    rigid_body.py        NEW      make_rigid_rhs (uses loads + rotational)
    zero_roll.py         NEW      point-mass frame and its rate (§4.10)
    rotational.py        CHANGED  batched I (N,3,3)
    attitude.py          CHANGED  quat_from_matrix, quat_multiply, quat_exp (scalar-first; wraps scipy like rotation_matrix)
    rail.py              CHANGED  on_rail_state hook (rigid: q_rail, ω = 0)
    translational.py     unchanged
  actuators/
    rigid_body.py        NEW      rigid_body_loads(actuator) -> force + moment
  estimation/
    ekf.py               NEW      ErrorStateEkf, NavEstimate (§8)
    alignment.py         NEW      TRIAD pad alignment, P0 (§8.5)
    kalman.py            CHANGED  gated_update (Joseph form kept)
    vertical.py          unchanged
  control/
    tasks.py             CHANGED  Task.pipelined
  simulations/
    march.py             CHANGED  layout slices, after_step, StepStart.rates()
    flight.py            CHANGED  dynamics switch, t0 != 0, stop_at="apogee"
    reduction.py         NEW      reduce(), PlanarStart, ReductionReport, wind_from_attitude (§6)
    scenario_models.py   CHANGED  dynamics_from_scenario, rigid-body model resolution
    avionics/__init__.py NEW
    avionics/sensing.py  NEW      Sensing (truth → readings) for any model
    avionics/loop.py     NEW      Avionics (tasks, EKF, consumer, logs, SensorLog)
    scenario_avionics.py NEW      [avionics] → Avionics
    control_loop.py      unchanged
tests/
  unit/dynamics/test_loads.py, test_rigid_body.py, test_zero_roll.py, test_models.py
  unit/simulations/test_flight_planar.py, test_flight_6dof.py, test_reduction.py, test_avionics.py
  unit/models/sensors/test_inertial.py, test_barometer.py, test_gps.py, test_magnetometer.py
  unit/estimation/test_ekf.py, test_alignment.py, test_gated_update.py
  analytic/test_rigid_body_analytic.py
  validation/test_reduction.py, test_ekf_consistency.py        (marker validation)
dev/docs/latex/  systems/flight.tex, analysis/projection.tex, models/sensors.tex, models/aerodynamics.tex,
                 models/mass.tex, models/thrust.tex, control/estimation.tex — labels of §4, §6.3, §7, §8
```

`simulations/avionics/` is a sub-package of `simulations` (L3), so `tools/layers.py` needs no new entry. `estimation` (L2) imports only `models` (L1) and below.

<a id="12-dataflow"></a>
## 12. Data flow per step

```
march step k   (t_lo → t_hi; every task time is a grid point)
│
├─ before_step(StepStart(t_lo, y, on_rail, rates()))
│    └─ Scheduler.advance(t_lo)
│         ├─ publish due results (GPS fixes in flight, consumer commands → actuator.command)
│         ├─ sensor tasks due:  Sensing reads y, Dynamics.body_axes, rates(), MassProperties → readings (own RNG)
│         ├─ EKF: predict on IMU reading; update baro / mag; GPS fix → replay + update
│         └─ consumer task due: consumer(NavEstimate) → result after its latency
│
├─ rail members:  make_rail_rhs (s, ṡ, m)  →  Dynamics.on_rail_state
├─ free members:  Dynamics.free_rhs  (4 RK4 stages, same `step`, same actuator command)
│     point:   make_point_rhs → total_force                         (unchanged)
│     rigid:   make_rigid_rhs → total_loads:
│                Surroundings.at → v_rel → R^T → FlowAngles → q̄, Ma
│                MassProperties.at(m) → x_cg, I
│                thrust (axis, misalignment, offset) · axial · normal @ CP · damping · roll · jet · chute · weight
│                actuators.loads(VehicleState with q, ω, α) · extras
│                planar: project F, M, ω (and v_air before all of it)
│                → (v, F/m, −ṁ, ½ q⊗ω, I⁻¹(M − ω×Iω))
├─ events (rail exit, apogee, canopy, touchdown) by bisection, as today
└─ Dynamics.after_step: normalise q, re-project planar
```

<a id="13-tests"></a>
## 13. Test strategy

TDD per ticket (tests first). Default run = unit + analytic; `validation` and `perf` markers run on demand. `tests/test_model_docs.py` stays green in every ticket (labels added with the code).

<a id="13-1"></a>
### 13.1 Regression

- **Point mass bit-identical**: the demo scenario and every existing flight test give `np.array_equal` trajectories before/after T0 and A4 (golden arrays captured from `main` at the start of T0).
- `total_loads` with `x_b = v̂_rel` returns exactly `total_force` (point-mass limit of §4.3).

<a id="13-2"></a>
### 13.2 Unit

- Flow angles: hand cases (pure pitch, pure yaw, `α_t` > 90°, zero speed).
- Load signs: CP aft of CG and `α > 0` → nose-down moment; `C_mq < 0` opposes `q`; misalignment `ε` in body `y` gives a yaw moment of `T ε (x_n − x_cg)` (small angle).
- Mass properties: `x_cg(m_0)`, `x_cg(m_dry)` endpoints; `I(m)` equals `inertia_tensor` from `inertia.py`; consistent with `centre_of_mass.py` for a linear burn.
- Planar constraint idempotent; `after_step` keeps `|q| = 1` and `y_b = n` to 1e-12.
- Rail: a rigid body on the rail gives the same `(s, ṡ, m)` and exit speed as the point mass, bit for bit.

<a id="13-3"></a>
### 13.3 Analytic (`tests/analytic/test_rigid_body_analytic.py`)

| Check | Set-up | Expected |
|---|---|---|
| Torque-free axisymmetric body | vacuum, no thrust, `ω_0 = (p, q0, 0)` | transverse `ω` rotates in body axes at `λ = (I_a − I_t) p / I_t`; `H_ned` and `½ωᵀIω` constant (RK4 tolerance) |
| Pitch oscillation ("wind tunnel") | no gravity, no thrust, mass 1e9 kg (speed constant), `α_0 = 2°` | `θ(t)` = damped oscillation with `ω_n² = q̄ S C_Nα ℓ / I_yy`, `ζ = −q̄ S d² C_mq / (4 V I_yy ω_n)`; frequency and decay rate to 1e-3 |
| Vacuum ballistic | no aero, no thrust | same path as `tests/analytic/test_vacuum_ballistic.py` for planar and 6DOF |
| Misalignment in vacuum | constant `ε`, no aero | `ω̇ = I⁻¹ (r_n × T x_t)` at t=0 exactly |
| Energy | vacuum, no thrust, spinning, tumbling | `½ m v² + ½ ωᵀIω + m g h` conserved to RK4 tolerance; with drag, strictly decreasing |

<a id="13-4"></a>
### 13.4 Cross-checks between models

- **6DOF ≡ planar**: no wind (or wind in the plane), no roll forcing, misalignment in the plane: trajectories agree to 1e-9 relative (`flight.tex` `\simtodo`).
- **Vertical, no wind**: point, planar and 6DOF give the same apogee to 1e-9 (α stays 0).
- **Weathercock limit**: scaling `C_Nα` and `|C_mq|` up (×1, ×4, ×16, ×64 with `max_step` adjusted) makes the planar apogee converge monotonically to the point-mass apogee with wind.
- **Reduction**: §6.5 pass criteria.

<a id="13-5"></a>
### 13.5 Sensors and EKF

- Sensors: zero spec = identity; 1e5-sample mean/std within 5 standard errors; white-noise Allan slope −½; GM autocorrelation `e^{−τ/T}`; scale/misalignment matrix applied; saturation and quantisation; lever-arm centripetal term at a known spin; accelerometer reads `+g0` along up at rest on any rail; GPS loses fix above `a_max` and returns after `reacquire`; GPS reading is of the state at its time of validity; same `(seed, name)` → same stream; readings do not depend on `max_step`.
- EKF: every `F` and `H` against central finite differences of the nominal model (1e-6); noiseless sensors → estimate tracks truth (position < 1 cm over a 30 s flight); static pad: converges, `P` stays symmetric positive definite; injected gyro bias recovered within 3σ after alignment; an injected 10σ baro outlier is rejected and logged; GPS replay gives the same estimate as an update at the true time; TRIAD on a 90° and an 85° rail gives the true attitude to the noise level (no singularity).
- Consistency (`validation`): 100 Monte Carlo flights, NEES and NIS inside the 95 % χ² bands (Bar-Shalom, Li & Kirubarajan 2001); reported, not asserted, for the default tuning.

<a id="14-nfr"></a>
## 14. Non-functional decisions

- **Run time.** Rigid-body RHS ≈ 3–5× the point mass per stage (one batched 3×3 solve, quaternion, loads breakdown). Target: a 60 s 6DOF flight at 5 ms step under 10 s on the dev laptop (`perf` test). Ensembles stay vectorised over members for the dynamics; the avionics loop serves one member (as the control loop does).
- **EKF cost.** 15×15 at 100 Hz for 60 s: ~6 000 predictions, well under 1 s in numpy. No numba/C needed.
- **Numerics.** Quaternion normalised after each step (not inside RK4 stages); `P` symmetrised after each update; step-size guard `ω_n Δt ≤ 0.3` (§5.4); all random draws per reading/step, never inside RHS stages.
- **Determinism.** Same seed → same trajectory and same sensor streams, independent of `max_step` and of which sensors are enabled.
- **No new dependencies.** numpy/scipy only (`scipy.stats.chi2` for the gate; `Rotation` for quaternion ↔ matrix, wrapped in `attitude.py` like `rotation_matrix`). Library-version questions (e.g. `Rotation.from_matrix` behaviour on scipy 1.18) are for the developer to confirm with Context7 at implementation time; no cached facts yet (no Context7 call was needed for this design).

<a id="15-decisions"></a>
## 15. Decisions required

> **Resolved by the user on 2026-12-25 (these override the recommendations below where they differ):**
> - **D1:** 6DOF 14-column layout + plane projection (as recommended).
> - **D2:** R3, the air-relative-velocity plane with in-plane wind kept (as recommended).
> - **D3:** both sources accepted, exactly one per motor: an explicit `propellant_inertia` at ignition (scaled by m_p/m_p0) **or** grain geometry (length, outer and core diameter), from which the code computes the burning grain's inertia.
> - **D4:** extend the OpenRocket build-up normal force / CP to **Mach 3** (supersonic fin and body terms as in OpenRocket). A user table (CFD etc.) overrides it. If the active data does not cover the flight's Mach number → `ModelError` (no warning-and-continue).
> - **D5:** axial coefficient `C_A(M, α)`: default = OpenRocket's α correction of axial drag; a user table `c_d(M, α)` overrides it.
> - **D6:** the EKF navigates the IMU point. The IMU truth is built from the CG acceleration + ω̇×r + ω×(ω×r) (+ noise when enabled); `to_cg` converts back.
> - **D7:** buffer and replay delayed GPS fixes (as recommended).
> - **D8:** point mass under the canopy; a better model later (as recommended).

Each needs the user's choice before the tickets that depend on it start. Recommendation in bold.

<a id="d1"></a>
### D1. How planar is represented (blocks A4)

| Option | Pros | Cons | Cost |
|---|---|---|---|
| **A. 6DOF layout + constraint (14 columns, projections)** | One RHS for planar and 6DOF; planar ≡ 6DOF test is structural; reduction output is a normal state; matches eci-frames §6.3 "constraint, not zeros" | 5 redundant columns; quaternion must be re-projected each step | lowest code |
| B. Dedicated 9 columns `(pos, vel, mass, pitch, pitch_rate)` | Smaller state; pitch angle readable directly | Second RHS and attitude code path; conversions for sensors/actuators | +1 module |
| C. True 2D components `(x, z, v_x, v_z, θ, q, m)` | Closest to the report's equations | Breaks the shared 3D vector path the user asked for; separate forces | highest |

<a id="d2"></a>
### D2. 6DOF → planar reduction method (blocks R1)

| Option | Pros | Cons | Cost |
|---|---|---|---|
| R1 Fixed launch plane | Trivial; stable plane | Loses sideways ground speed; error grows with drift | S |
| R2 Ground-velocity plane, crosswind dropped (report) | Simple; V, γ exact at the instant without wind | Crosswind lost from airspeed `≈ (w⊥/V)²`; no bound; wind-free version first-order wrong | S |
| **R3 Air-relative plane in the air-mass frame (+ in-plane wind profile, lateral diagnostics)** | Exact for a point mass in uniform wind; error bound `(Δw⊥/V)²` under shear; equals R2 when no wind is known | Needs a wind hint to beat R2; attitude still drops `β` (second order) | M |
| R4 R3 + decoupled lateral states (pseudo-5DOF) | Third-order error | As much code as the 6DOF it replaces | L |
| R5 No translational reduction (3D point-mass predictor) | Zero reduction error for point-mass predictors; same cost here | Not a planar model; no pitch dynamics | none (exists) |

Recommendation: **R3** for the planar 3DOF predictor, and note that R5 is free when the predictor is a point mass.

<a id="d3"></a>
### D3. Propellant inertia source (blocks A1, A2)

| Option | Pros | Cons | Cost |
|---|---|---|---|
| **A. Explicit `motor.propellant_inertia` at ignition, scaled by `m_p/m_p0`** | Honest input; any grain; no hidden model | Scaling ignores the core growing (core burner inertia falls slower than mass) | S |
| B. Grain geometry (core burner) through `models/thrust/grain.py` | Physically shaped `I_p(t)` | Needs grain dimensions and density, not in the config today | M |
| C. Reinterpret `motor.inertia_contribution` | No new key | Its meaning is undocumented (RP-029 decided not to reinterpret it) | S, risky |

<a id="d4"></a>
### D4. Normal force above Mach 1 (blocks A2)

| Option | Pros | Cons | Cost |
|---|---|---|---|
| **A. Build-up up to Ma 1; above that a user table is required, else `ModelError`** | Never an invented number | A supersonic flight needs the user's data (CFD/OpenRocket export) | S |
| B. Hold the Ma = 1 values above Ma 1 with a warning | Always runs | Plausible-looking wrong CP/`C_Nα` (CP moves aft supersonically) | S |
| C. Implement supersonic fin `C_Nα` (thesis 3.41–3.49) | Self-contained | New aero work, validation needed | L |

<a id="d5"></a>
### D5. Axial force at incidence (blocks A3)

> **Status:** D5 is now implemented (OpenRocket axial multiplier, nonlinear C_N, supersonic fin K1-K3): see `dev/docs/architecture-alpha-drag.md`. The text below is the original decision record; the `C_A := C_D0(Ma)` placeholder in §3.3 is superseded.

| Option | Pros | Cons | Cost |
|---|---|---|---|
| **A. `C_A = C_D0(Ma)` (no α dependence)** | Reuses today's drag; point-mass limit exact | Under-predicts drag at large α (after rail exit in wind) | none |
| B. OpenRocket axial-drag α correction (Niskanen 2013) | Better at large α | Needs transcription and tests; constants to verify | M |
| C. User table `C_A(Ma, α)` | Data-driven | Data rarely available | M |

<a id="d6"></a>
### D6. Which point the EKF navigates (blocks E1)

| Option | Pros | Cons | Cost |
|---|---|---|---|
| **A. IMU point; `to_cg` helper (report eq. 9.1.1)** | Standard; filter needs no CG(t); matches the user's report | Consumer must convert when it needs the CG | S |
| B. CG | Direct state for the predictor | Filter needs CG(t) and `ω̇` (not measured) for the lever arm | M |

<a id="d7"></a>
### D7. Delayed GPS fixes (blocks E3)

| Option | Pros | Cons | Cost |
|---|---|---|---|
| **A. Buffer and replay (Larsen et al. 1998)** | Exact for the linearised filter; small buffer | A little more code | S–M |
| B. Treat as current | Trivial | Error `v · latency` (≈ 10 m at 200 m/s, 50 ms) | none |
| C. State augmentation (stochastic cloning) | Rigorous | Larger state, more code than A for no gain here | M |

<a id="d8"></a>
### D8. Rigid body under a canopy (blocks A4)

| Option | Pros | Cons | Cost |
|---|---|---|---|
| **A. Switch the member to point-mass behaviour at the first opening** | Descent unchanged from today; no invented riser data | No attitude under canopy (sensors then read the zero-roll frame) | S |
| B. Keep the rigid body, canopy force at a riser point | Attitude under canopy | Needs riser geometry and canopy dynamics; a two-body problem in reality | L |
| C. End the run at the first opening | Simplest | Loses landing point | S |

<a id="16-rejected"></a>
## 16. Rejected options

| Option | Why not |
|---|---|
| Separate RHS per model (point / planar / 6DOF each with its own forces) | Against the user's "one shared code path"; triples the force code to verify. |
| Euler angles for 6DOF or for pad alignment | Singular at vertical flight / on a vertical rail (`flight.tex` already chose quaternions); TRIAD for alignment. |
| `d(Iω)/dt` with `İω` in the moment equation | Not a physical moment for a rocket; the real variable-mass effect is jet damping (§4.6). |
| Reusing `AeroModel.coefficients().lift` for the normal force | Its meaning differs between adapters (§2); an explicit `LiftingAero` contract instead. |
| Crosswind kept only as an airspeed correction in a planar model | The drag would not lie along the planar `v_rel`: not a planar model; R3 makes the airspeed exact anyway. |
| Attitude reduction that keeps `α_t` in the plane | Overstates in-plane lift and pitch moment by the dropped yaw part. |
| Tip-off at rail exit | Needs lug positions and rail stiffness; small for a well-guided rail; can come later as a rail-exit impulse. |
| Wind estimation inside the EKF (wind states) | Not observable without an airspeed sensor or an aero model in the filter; offered instead as the attitude-based helper for the reduction (§6.3). |
| Earth rate / rotating Earth in the EKF | Flat Earth everywhere in the library; ~7e-5 rad/s is below the user's gyro noise. |
| A single scalar `noise_std` for the IMU (today's `SensorSpec`) | Cannot express density, drift, scale or misalignment, and does not tie `Q` to the sensor. Kept for the vertical loop only. |
| Merging `FlightControl` into `Avionics` now | Would touch the working vertical loop and its QA; can be done later behind the same `Scheduler`. |

<a id="17-questions"></a>
## 17. Questions to stress-test with the user

1. **Q1** Planar as a *plant* (simulation): is the rail plane the right default plane, with crosswind projected out and logged? Or do you only need planar as a *predictor* started from `reduce()`?
2. **Q2** In your controller, where does the wind hint for `reduce()` come from: forecast/sounding, zero (your report's method), or the attitude-based estimate after burnout?
3. **Q3** Do you have the propellant inertia (CAD / motor data), or only grain dimensions (D3)?
4. **Q4** Where will `C_mq` and `C_lp` come from (OpenRocket export, CFD, hand formula)? Should the library offer a clearly labelled Barrowman/Niskanen estimate, or stay input-only?
5. **Q5** Jet damping on by default — acceptable? (It is small but real; switchable.)
6. **Q6** Under a canopy the rigid body becomes a point mass (D8-A). Is attitude during descent ever needed?
7. **Q7** Is a generic `stop_at="apogee"` and a mid-flight start (`t0 ≠ 0`) in `run_flight` welcome, given the predictor itself lives in `simulation-3`?
8. **Q8** Do you need the old `[control]` loop (vertical KF + target-apogee demo) and the new `[avionics]` loop in the same flight, or is one at a time enough?
9. **Q9** Magnetometer in flight: full 3-axis update, heading-only, or pad-only (motor currents and steel near the BNO055)?
10. **Q10** GPS: is the MAX-M10S expected to keep lock during boost; what latency and reacquisition time do you see on the bench?
11. **Q11** The EKF navigates the IMU point and you convert to the CG (your eq. 9.1.1, D6-A) — fine?
12. **Q12** Will any configuration fly above Mach 1 (EuRoC 9 km)? That decides how urgent D4 is.
13. **Q13** Should the EKF also run on the point-mass plant (attitude from the zero-roll frame), or only on planar/6DOF plants?

<a id="18-sources"></a>
## 18. Sources

From memory; titles and section numbers to be verified before they are cited in the report or the LaTeX (the `research` agent can check them against primary sources on request).

- Etkin, B., *Dynamics of Atmospheric Flight*, Wiley 1972 (Dover 2005) — flight in a steady wind as flight relative to the air mass.
- Etkin, B., Reid, L. D., *Dynamics of Flight: Stability and Control*, 3rd ed., Wiley 1996 — longitudinal/lateral decoupling for symmetric flight.
- Stevens, B. L., Lewis, F. L., Johnson, E. N., *Aircraft Control and Simulation*, 3rd ed., Wiley 2016 — flat-Earth 6DOF, wind entering through the relative velocity.
- Zipfel, P. H., *Modeling and Simulation of Aerospace Vehicle Dynamics*, 3rd ed., AIAA 2014 — 3/5/6DOF hierarchy, pseudo-5DOF.
- Murphy, C. H., *Free Flight Motion of Symmetric Missiles*, BRL Report 1216, 1963; McCoy, R. L., *Modern Exterior Ballistics*, Schiffer 1999 — symmetric-body angular motion, modified point mass.
- Box, S., Bishop, C. M., Hunt, H., "Stochastic six-degree-of-freedom flight simulator for passively controlled high-power rockets", *J. Aerospace Eng.* 24(1), 2011.
- Niskanen, S., *OpenRocket technical documentation* / MSc thesis, 2013 — normal force, CP, pitch and roll damping approximations.
- Barrowman, J. S., *The Practical Calculation of the Aerodynamic Characteristics of Slender Finned Vehicles*, MSc thesis, Catholic University of America, 1967.
- Eke, F. O., Mao, T. C., "On the dynamics of variable mass systems", *Int. J. Mech. Eng. Education* 30(2), 2002; Thomson, W. T., *Introduction to Space Dynamics*, 1961/1986 — jet damping, `I ω̇` form.
- Solà, J., "Quaternion kinematics for the error-state Kalman filter", arXiv:1711.02508, 2017 — ESKF equations, injection, reset Jacobian.
- Markley, F. L., Crassidis, J. L., *Fundamentals of Spacecraft Attitude Determination and Control*, Springer 2014 — MEKF, TRIAD.
- Shuster, M. D., Oh, S. D., "Three-axis attitude determination from vector observations", *J. Guidance and Control* 4(1), 1981 — TRIAD/QUEST.
- Groves, P. D., *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*, 2nd ed., Artech House 2013 — IMU error models, noise-density conventions, lever arms.
- IEEE Std 952-1997 — Allan variance, ARW, bias instability, rate random walk.
- Larsen, T. D., Andersen, N. A., Ravn, O., Poulsen, N. K., "Incorporation of time delayed measurements in a discrete-time Kalman filter", IEEE CDC 1998.
- Bar-Shalom, Y., Li, X.-R., Kirubarajan, T., *Estimation with Applications to Tracking and Navigation*, Wiley 2001 — gating, NEES/NIS.
- Bucy, R. S., Joseph, P. D., *Filtering for Stochastic Processes with Applications to Guidance*, 1968 — Joseph form.
- User's report, *CLES-FACIL — Air Brake* (intermediate), §2.1, §2.2.5, §9.1 and Table 11 — requirements and sensor values, not the method.

<a id="19-tickets"></a>
## 19. Tickets

Order: **T0 → (A1 ∥ A2 ∥ S1 ∥ E1) → A3 → A4 → B1 → B2 → R1 → R2**, and **S2 → E2 → E3 → E4 → E5** once their inputs exist. 3DOF before 6DOF before reduction is kept; sensors and the EKF core can start in parallel right after T0 because they touch other files. Each ticket adds its LaTeX labels (§4, §6.3, §7, §8) in the same change so `tests/test_model_docs.py` stays green; each lists the spec slice it needs. Sizes: S ≤ ½ day, M ≈ 1–2 days, L ≈ 3+ days of agent work.

### [DE-T0] Layout-driven march and the `Dynamics` seam (point mass only) — M
- **Module/boundaries:** `simulations/march.py`, `simulations/flight.py`, `types/state.py`, `types/trajectory.py`, `dynamics/models.py` (new, `Dynamics` protocol + `PointMass`), `dynamics/attitude.py` (add `quat_multiply`, `quat_exp`, `quat_from_matrix`), tests under `tests/unit/simulations/`, `tests/unit/types/`, `tests/unit/dynamics/test_attitude.py`
- **Assignee:** developer
- **depends_on:** []
- **parallel_safe:** false
- Spec slice: §3.2, §3.4, §5.2. Capture golden point-mass trajectories from `main` first; replace literal column indices with layout slices; `FlightModels` delegates to `Dynamics`; `StepStart.rates()`; `after_step` hook (no-op for the point mass); `run_flight(dynamics=PointMass())`. Rewrite `planar_state`/`sixdof_state` to the 14-column layout and fix their two tests. Acceptance: every existing test green, point results `np.array_equal` to the goldens.

### [DE-A1] Rigid-body config — S
- **Module/boundaries:** `config/rocket.py`, `config/motor.py`, `config/scenario.py`, `config/_migration_hints.py`, `tests/unit/config/`, `examples/demo_rocket.toml` (only if the typed `inertia_dry` needs it)
- **Assignee:** developer
- **depends_on:** [DE-T0]
- **parallel_safe:** true
- Spec slice: §10 (`[rocket]`, `[rocket.rigid_body]`, `[motor]`), decisions D3, D4. Type `inertia_dry` (`roll`, `pitch`, `yaw`); `RigidBodySpec`; motor `propellant_inertia`, `nozzle_station`, `misalignment`; validator: `dynamics != "point"` requires the block and names missing keys. No physical defaults.

### [DE-A2] Mass properties and normal-force contract — M
- **Module/boundaries:** `models/mass/properties.py` (new), `models/aerodynamics/lifting.py` (new), `models/protocols.py` (add `LiftingAero`), `tests/unit/models/mass/`, `tests/unit/models/aerodynamics/`, `dev/docs/latex/models/mass.tex`, `dev/docs/latex/models/aerodynamics.tex`
- **Assignee:** developer
- **depends_on:** [DE-T0]
- **parallel_safe:** true
- Spec slice: §4.4, §4.5, D3, D4. `MassProperties.at(mass) -> (x_cg, I (N,3,3))` with its own pydantic config (plain numbers, no `config/` import beyond L0); `buildup` and `table` adapters; Ma > 1 per D4.

### [DE-S1] Sensor specs and error models — M
- **Module/boundaries:** `config/avionics.py` (new), `models/sensors/inertial.py`, `barometer.py`, `gps.py`, `magnetometer.py` (new), `models/sensors/quantities.py`, `tests/unit/models/sensors/`, `dev/docs/latex/models/sensors.tex`
- **Assignee:** developer
- **depends_on:** [DE-T0]
- **parallel_safe:** true
- Spec slice: §7.3–§7.7, §10 (`[avionics.*]` sensor blocks only, not `[avionics.ekf]`). Pure error models with their own RNG and error states; statistics tests of §13.5. `scenario.py` is not touched here (DE-E4 adds the block).

### [DE-E1] Error-state EKF core — L
- **Module/boundaries:** `estimation/ekf.py` (new), `estimation/kalman.py` (`gated_update`), `tests/unit/estimation/test_ekf.py`, `test_gated_update.py`, LaTeX `control/estimation.tex` (or the file the LaTeX layout uses for estimation)
- **Assignee:** developer
- **depends_on:** [DE-T0]
- **parallel_safe:** true
- Spec slice: §8.1–§8.4 (without replay), §8.6, D6. Predict, baro/GPS/mag/ZUPT updates, gating, injection + reset, `NavEstimate`, `to_cg`, `as_vertical_estimate`. Takes noise numbers as plain floats (Q from specs is wired in DE-E4). Jacobians checked by finite differences.

### [DE-A3] Body loads — M
- **Module/boundaries:** `dynamics/loads.py` (new), `dynamics/rotational.py` (batched `I`), `actuators/rigid_body.py` (new), `tests/unit/dynamics/test_loads.py`, `tests/unit/actuators/`, LaTeX `systems/forces.tex`, `models/thrust.tex`
- **Assignee:** developer
- **depends_on:** [DE-A2]
- **parallel_safe:** false
- Spec slice: §3.3, §4.2, §4.3, §4.6, §4.7, D5. `FlowAngles`, `total_loads` with breakdown; point-mass limit equals `total_force` exactly; sign tests; `rigid_body_loads(actuator)`.

### [DE-A4] Planar 3DOF runs — L
- **Module/boundaries:** `dynamics/rigid_body.py` (new), `dynamics/models.py` (`Planar`), `dynamics/rail.py` (`on_rail_state`), `simulations/flight.py`, `simulations/scenario_models.py`, `simulations/flight_history.py`, `tests/unit/simulations/test_flight_planar.py`, LaTeX `systems/flight.tex`, `systems/rail.tex`
- **Assignee:** developer
- **depends_on:** [DE-A1, DE-A3]
- **parallel_safe:** false
- Spec slice: §4.8, §4.9, §5 (all), D1, D8. Remove the `ModelError` for `"planar"`; rail attach/exit; canopy switch; step-size guard; aux outputs; pitch-oscillation analytic test (§13.3 row 2) and the weathercock-limit cross-check.

### [DE-B1] 6DOF runs — M
- **Module/boundaries:** `dynamics/models.py` (`SixDof`), `dynamics/rigid_body.py`, `simulations/flight.py`, `simulations/scenario_models.py`, `tests/unit/simulations/test_flight_6dof.py`, LaTeX `systems/flight.tex`
- **Assignee:** developer
- **depends_on:** [DE-A4]
- **parallel_safe:** false
- Spec slice: §3.1, §4.3 (roll), §4.6, §4.7. Full Euler equation, roll damping/forcing, misalignment, jet damping, actuator state columns (wheels) in a flight.

### [DE-B2] Analytic and cross-model checks — M
- **Module/boundaries:** `tests/analytic/test_rigid_body_analytic.py` (new), `tests/unit/simulations/test_model_crosscheck.py` (new)
- **Assignee:** developer
- **depends_on:** [DE-B1]
- **parallel_safe:** true
- Spec slice: §13.3, §13.4. Tests only; any bug found goes back as a fix in the owning module with a note.

### [DE-R1] Reduction function and mid-flight starts — M
- **Module/boundaries:** `simulations/reduction.py` (new), `simulations/flight.py` (`t0 ≠ 0`, `stop_at`), `simulations/march.py` (apogee stop only), `tests/unit/simulations/test_reduction.py`, LaTeX `analysis/projection.tex`
- **Assignee:** developer
- **depends_on:** [DE-B1]
- **parallel_safe:** false
- Spec slice: §6.3, §6.4, §6.5 pass criteria, D2. `reduce(state, wind_hint, method="air-relative" | "ground-velocity" | "launch-plane")` (all three kept for comparison), `PlanarStart`, `ReductionReport`, `wind_from_attitude`.

### [DE-R2] Reduction error study — M
- **Module/boundaries:** `tests/validation/test_reduction.py` (new), `tests/validation/conftest.py`
- **Assignee:** developer
- **depends_on:** [DE-R1, DE-B2]
- **parallel_safe:** true
- Spec slice: §6.5. Case table, CSV/markdown summary into `temporary/`; a short results note `dev/docs/reduction-study-notes.md` for the user's report.

### [DE-S2] Truth sensing for every model — M
- **Module/boundaries:** `dynamics/zero_roll.py` (new), `dynamics/models.py` (`body_axes` of the three models), `simulations/avionics/__init__.py`, `simulations/avionics/sensing.py` (new), `control/tasks.py` (`pipelined`), `tests/unit/dynamics/test_zero_roll.py`, `tests/unit/simulations/test_sensing.py`, `tests/unit/control/`
- **Assignee:** developer
- **depends_on:** [DE-S1, DE-A4]
- **parallel_safe:** false
- Spec slice: §4.10, §7.1, §7.2. The rigid-body part is tested on planar here and on 6DOF once DE-B1 has landed (add those cases in DE-E4 if B1 is not yet merged).

### [DE-E2] Pad alignment and liftoff — M
- **Module/boundaries:** `estimation/alignment.py` (new), `estimation/ekf.py` (ZUPT/liftoff state machine), `tests/unit/estimation/test_alignment.py`
- **Assignee:** developer
- **depends_on:** [DE-E1]
- **parallel_safe:** true
- Spec slice: §8.5. TRIAD (no Euler), no-magnetometer path with `pad_roll_deg`, `P0` from specs, liftoff detection from readings only.

### [DE-E3] Delayed GPS replay — S
- **Module/boundaries:** `estimation/ekf.py` (buffer + replay), `tests/unit/estimation/test_ekf_replay.py`
- **Assignee:** developer
- **depends_on:** [DE-E2]
- **parallel_safe:** false
- Spec slice: §8.4 "Delayed GPS fixes", D7.

### [DE-E4] Avionics loop in a flight — L
- **Module/boundaries:** `simulations/avionics/loop.py` (new), `simulations/scenario_avionics.py` (new), `simulations/flight.py` (wiring), `config/scenario.py` (`avionics` block), `config/avionics.py` (`[avionics.ekf]`), `types/results.py` (`SensorLog`), `tests/unit/simulations/test_avionics.py`
- **Assignee:** developer
- **depends_on:** [DE-S2, DE-E3, DE-B1]
- **parallel_safe:** false
- Spec slice: §8.3 (Q from specs), §9, §10 (`[avionics]`), Q8. Tasks, consumer hook, actuator wiring per model, logs, `SensorLog`, Q/R/P0 from the specs.

### [DE-E5] EKF consistency study — M
- **Module/boundaries:** `tests/validation/test_ekf_consistency.py` (new)
- **Assignee:** developer
- **depends_on:** [DE-E4]
- **parallel_safe:** true
- Spec slice: §13.5 last bullet. NEES/NIS over 100 MC flights per model, report to `temporary/` and a notes file.

### [DE-D1] Examples and README — S
- **Module/boundaries:** `examples/demo_6dof.py`, `examples/demo_ekf.py` (new), `README.md` (via readme-keeper), `tests/test_examples.py`
- **Assignee:** developer
- **depends_on:** [DE-E4, DE-R1]
- **parallel_safe:** true
- Spec slice: §6.4, §8.6, §9. A 6DOF flight with wind; an EKF run with the user's Table 11 sensors and a consumer that only prints the estimate.
