# Architecture: sensors, estimation, air brakes, reaction wheels

## Кратко (RU)

- Пять независимых частей: датчики, фильтр Калмана, воздушные тормоза, маховики и контур управления.
  Каждую можно запустить отдельно в ноутбуке, без полёта.
- Датчик = истинное значение + смещение + шум. Фильтр ничего не знает о тормозах и маховиках.
- Тормоза: три сменные модели сопротивления (постоянная прибавка, линейная по выдвижению, полная
  таблица) плюс нелинейная прибавка `c_a(M, ext)`. Все идут через единственный путь расчёта
  сопротивления.
- Маховик: сначала одна ось, затем n маховиков с любыми осями. Это отдельная симуляция вращения, с
  полётом материальной точки она не связана.
- Контур: датчик -> оценка -> регулятор -> привод на фиксированной частоте. Регулятор видит только
  оценку. Демо-регулятор выводит ракету на заданный апогей.
- Полёт без управления от контура не меняется ни на бит. Исправление шага на выгорании (F4) слегка
  меняет все полёты: сейчас сгорает лишних около 0.4 г топлива.
- Работа разбита на 7 кусков, два разработчика могут идти параллельно.

## Contents

[0 Rules](#s0) · [A Sensors](#a) · [B Estimation](#b) · [C Air brakes](#c) ·
[D Reaction wheels](#d) · [E The loop](#e) · [F Flight features](#f) · [G Defaults](#g) ·
[H Left out](#h) · [I Work split](#i)

<a id="j"></a>
## J. Actuators are adapters (overrides C.1, C.3, D, E where they differ)

User, 2026-12-20: the rocket simulation comes first. Actuation is a separate system, an adapter and
not something built into the rocket: the rocket hands over its state, the actuator answers with
forces and moments.

    rocket simulation  -- VehicleState -->  actuator          (brake, wheels, anything else)
    rocket simulation  <-- Loads --------   force + moment

**Contract** (`actuators/interface.py`, new package `actuators/`, L2):

```python
@dataclass(frozen=True)
class VehicleState:              # everything an actuator may look at
    t: float
    velocity_air: np.ndarray     # velocity through the air, NED
    mass: np.ndarray
    density: np.ndarray; mach: np.ndarray; alpha: np.ndarray
    attitude: np.ndarray | None = None       # q, rocket -> NED; None for the point mass
    rate: np.ndarray | None = None           # omega, rocket axes; None for the point mass
@dataclass(frozen=True)
class Loads:
    force: np.ndarray            # (..., 3), NED
    moment: np.ndarray           # (..., 3), rocket axes, about the centre of mass
class Actuator(Protocol):
    makes_moment: bool
    def command(self, t: float, value) -> None             # held until the next command
    def loads(self, vehicle: VehicleState) -> Loads        # no side effects
```

- The command changes once per control sample. `loads` is asked at every RK4 stage, because the force
  follows the speed inside a step. It must not change anything in the actuator.
- The rocket knows only this contract. No module outside `actuators/`, `control/` and the scenario
  wiring names a brake or a wheel.

**Air brake** (`actuators/airbrake.py`). The aerodynamic core stays untouched. The brake returns only
the drag it adds:

    F_brake = - q S_ref dC_D v_hat,       q = 1/2 rho |v_rel|^2
    constant:         dC_D = dC * ext
    linearized:       dC_D = c(M, alpha) * ext
    increment-table:  dC_D = c_a(M, ext)
    table:            dC_D = C_D(M, alpha, ext) - C_D(M, alpha, 0)

The last line is how a measured `C_D(M, alpha, ext)` fits an adapter: the subtraction still holds all
interaction between brake and body that the data has. If the rocket's own drag table is the `ext = 0`
slice, the sum is exactly the measured table. Otherwise the body keeps its own drag model and the data
gives only the change. The models therefore offer `increment(flow, extension)`; `AirbrakeAero` and the
`extension` argument of `drag_from_models` are dropped. The increment is drag only, along `-v_hat`;
lift and moment of a brake at incidence are zero and wait for a model with attitude.

**Reaction wheels** (`actuators/reaction_wheels.py`). Force zero, moment
`- A tau - omega x (A h)`. Wheels have a state of their own, `h`, which must be integrated together
with the body, so this actuator also offers `state0` and `state_rate(vehicle, h) -> tau`, and its
`loads(vehicle, h)` takes that state. Equations, signs, limits and tests of D stay. The body equation
becomes `I_b domega/dt = M - omega x (I_b omega)`, with `M` = external + actuator moments; it no
longer mentions wheels. `simulations/rotation.py` takes any actuator with a moment.

**In the flight.** A small wrapper turns an actuator into one of the existing `extra_forces` of
`dynamics/translational.py`, so `total_force` does not change. The point mass cannot turn, so it
refuses an actuator with `makes_moment = True` (clear error). The loop of E stays, and commands an
`Actuator` instead of a brake. The wrapper belongs to CTL-6.

**Tests to add:** `ext = 0` gives exactly zero force; body (`ext = 0` slice) plus increment equals the
full table; a toy actuator written in the test (constant side force, constant moment) works in the
flight and in the rotation run with no change to either; calling `loads` twice gives the same answer;
the point mass refuses a moment.

<a id="k"></a>
## K. Several rates and slow algorithms (overrides E.1 and E.2 where they differ)

User, 2026-12-20: sensors, the air-brake algorithm and the reaction wheel run at different rates, and
the air-brake optimisation may take longer than one sample.

The loop is a list of **tasks**, each with its own clock:

```python
@dataclass(frozen=True)
class Task:
    name: str
    rate_hz: float
    run: Callable[[float], Any]          # reads the newest data when it starts
    publish: Callable[[float, Any], None]  # hands the result over
    latency: float = 0.0                 # seconds of flight between start and publish
    start_time: float = 0.0
```

- A task starts at `start_time + k / rate`, works on what was known **then**, and its result appears
  `latency` later. Until then everyone keeps using the previous result (the brake holds or finishes its
  last command).
- A task never runs twice at once. If `latency > 1 / rate`, the starts that fall in the meantime are
  skipped, and the next start takes the newest estimate. No queue: old samples are never worked off.
- Every start and publish time is a grid point (`extra_points` of F4), so no RK4 step contains one. The
  physics step stays independent of all rates. Times are computed as `k / rate`, never added up.
- At equal times: publish, then sensors, then estimator, then controllers.
- `latency` is a number in the scenario, not the measured computing time: otherwise the result would
  depend on the computer. Measure the algorithm on the flight hardware and enter its worst case.
  A random latency can come later, from the run seed.

**Late results.** `StartAhead`, a small wrapper for any controller, hands it the estimate predicted to
`t + latency` with the command that is active meanwhile (the coast equation of E.3). The answer then
fits the moment it arrives.

**Tests to add:** 100 Hz sensor, 10 Hz brake task, 50 Hz third task: the start times are exactly
`k / rate`; a result is not visible before its latency; latency of 2.5 periods gives starts at 0, 3, 6
periods; latency 0 equals the loop without latency bitwise; with 0.3 s latency the apogee error with
`StartAhead` is smaller than without; the result does not depend on real computing time.

<a id="s0"></a>
## 0. Rules and file map

Stack unchanged: numpy, scipy, pydantic v2. Previous architecture: `architecture-eci-frames.md` §6.

```
config/sensors.py          SensorSpec
config/airbrake.py         Airbrake, AirbrakeDragSelection
models/sensors/            noisy.py (the sensor), quantities.py (what each one senses)
models/aerodynamics/airbrake.py   the drag models
models/actuation/          rate_limited.py (brake), reaction_wheel.py (wheel motor, allocation)
estimation/   NEW, L2      kalman.py, vertical.py, pressure_height.py
control/      NEW, L2      held.py (command hold), target_apogee.py (demo controller)
dynamics/rotational.py     one-axis and rigid-body equations with wheels
simulations/rotation.py    standalone rotation runs
simulations/control_loop.py   the loop inside a flight
```

- `tools/layers.py` gets `"estimation": 2, "control": 2`.
- One new layering test: no module in `estimation/` imports `control`, `dynamics`,
  `models.actuation` or `models.aerodynamics`.
- Axes: ground = NED; rocket = (forward, starboard, underside); `v_ned = R(q) v_rocket`, `q` scalar
  first. "Up" quantities carry `up` or `height` in the name.
- Docstrings use `Docs:` and no `Implements: eq:...`: the labels do not exist in the LaTeX yet, and
  `tests/test_model_docs.py` would fail. The pages `sensors.tex` and `actuation.tex` exist, so the
  family check passes, but their "nothing is coded" text becomes stale (user: LaTeX comes later).
- `api.py` is not touched. Notebooks import the modules directly, as they do with `run_flight`.

<a id="a"></a>
## A. Sensors

`y = x + b + sigma * n`, `n ~ N(0,1)`, then optionally `y = r * round(y / r)`.
`b = bias + bias_std * n_0` is drawn once, when the sensor is built.

```python
# config/sensors.py
class SensorSpec(ConfigModel):          # all >= 0 and finite, except bias
    noise_std: float = 0.0              # per reading, in the unit of the reading
    bias: float = 0.0
    bias_std: float = 0.0
    resolution: float = 0.0             # 0: no quantisation
    sample_rate_hz: float | None = None # None: the rate of the loop

# models/sensors/noisy.py
class NoisySensor:                      # fits the SensorModel protocol
    def __init__(self, spec: SensorSpec, rng: np.random.Generator, shape: tuple[int, ...] = ())
    bias: np.ndarray                    # the drawn bias, for tests and plots
    def measure(self, true_value: np.ndarray) -> np.ndarray
def sensor_rng(seed: int, name: str) -> np.random.Generator

# models/sensors/quantities.py  (pure; vectors are (..., 3))
def specific_force(acceleration, g) -> np.ndarray     # f = a - g
def axial(vector, axis) -> np.ndarray                 # vector . axis
```

| Sensor | True value | Unit |
|---|---|---|
| barometer | `atmosphere.state(altitude).ambient_pressure` | Pa |
| accelerometer | `(a - g) . x_r`, one axis, along the rocket | m/s^2 |
| gyro | `omega`, rocket axes, `shape=(3,)` | rad/s |

**What the accelerometer reads** (`a` = true acceleration, `g` = gravity vector, Down positive):

- At rest on a vertical rail `a = 0`, so it reads **+g0**, not 0. On a rail at elevation `el`:
  `g sin(el)`, because the sideways part is carried by the rail and is off the sensor axis.
- Free flight of the point mass: `(T - D)/m`. Gravity never appears.
- Vacuum coast: **0**, going up, at the top and going down. Coast with drag: negative, `-D/m`.

**Randomness.** Noise is drawn once per *reading*, never per integration step, so halving
`max_step` leaves the noise sequence identical. `sensor_rng` seeds from
`SeedSequence([seed, *name.encode()])`: each sensor has its own stream, and adding one does not
change the others. The barometer works in Pa, so its error in metres grows with height, as it should.

**Tests**
1. Zero spec: `measure(x) == x` exactly.
2. 1e5 readings of a constant: mean `x + bias` and std `sigma`, each within 5 standard errors.
3. Same seed and name: same readings; another name: uncorrelated. Draws do not depend on `max_step`.
4. Specific force: rest gives `(0,0,-g)` in NED and `+g` on the axis; free fall exactly 0; thrust `T`
   in vacuum `T/m` at any tilt.
5. Quantised readings are multiples of `r`, and at most `r/2` from the unquantised ones.

<a id="b"></a>
## B. Estimation

### B.1 Linear Kalman filter (`estimation/kalman.py`)

Pure functions, any dimension:

```python
@dataclass(frozen=True)
class Gaussian:  mean: np.ndarray; cov: np.ndarray           # (n,), (n, n)
def predict(state, F, Q, known_input=None) -> Gaussian       # x = F x + known_input; P = F P F' + Q
def update(state, z, H, R) -> Gaussian
```

`S = H P H' + R`, `K = P H' S^-1` (by `np.linalg.solve`, no explicit inverse), `x = x + K (z - H x)`,

    P = (I - K H) P (I - K H)' + K R K'          (Joseph form)

Joseph, not `(I - K H) P`: it stays symmetric and non-negative under rounding. At 3x3 the cost does
not matter. Different sensor rates need no extra code: predict every tick, call `update` only when a
reading arrives, with that sensor's `H` and `R`.

### B.2 Height and vertical speed (`estimation/vertical.py`)

State `x = [h, v, b]`: height above the pad, speed up, accelerometer bias. The accelerometer is the
**input**, the barometer the measurement. With `a_up = f_x * sin(el) - g`:

    h' = h + v dt + (a_up - b) dt^2/2       F = [[1, dt, -dt^2/2], [0, 1, -dt], [0, 0, 1]]
    v' = v + (a_up - b) dt                  G = [dt^2/2, dt, 0]
    b' = b                                  Q = sigma_a^2 G G'
    z = h + noise                           H = [1, 0, 0]

```python
@dataclass(frozen=True)
class VerticalEstimate:  time; height; speed; height_std; speed_std    # all the controller sees
class VerticalFilter:
    def __init__(self, acceleration_std, bias_std, height_std=0.1, speed_std=0.1)
    state: Gaussian
    def predict(self, upward_acceleration: float, dt: float) -> None
    def update_height(self, height: float, height_std: float) -> None
    def estimate(self, time: float) -> VerticalEstimate
```

`estimation/pressure_height.py`: `isa_height(p)` inverts the standard atmosphere (`np.interp` on
`ln p` over the existing `Isa`, 10 m nodes, -500 m to 40 km, interpolation error below 1 mm). Height
above the pad is `isa_height(p) - isa_height(p_pad)`, as a real altimeter does.
`height_std(p, pressure_std) = pressure_std * R T / (p g)`. The barometer bias is also in `p_pad`, so
it cancels to first order.

**How bias is handled.** The accelerometer bias is a state, starting at 0 with spread `bias_std`. It
is observable: a constant bias makes the predicted height drift by `b t^2/2` from the barometer.
Any constant part of the vertical error goes into it as well.

**When the model is wrong**

| Situation | Error | What we do |
|---|---|---|
| Tilt `d` away from the assumed `el` | `f_x (sin el - sin(el - d))`; small in coast, where `f_x = -D/m`; largest in the burn | use the rail elevation; `acceleration_std` floor 0.3 m/s^2 |
| Rail phase | the unmeasured sideways rail force: `g cos^2(el)`, 0.07 m/s^2 at 85 deg | ignored |
| Transonic, about M 0.8 to 1.2 | a shock at the static port shifts the pressure; the filter believes it | **not simulated**: our barometer reads the true static pressure. Do not trust results there |
| Real air is not ISA | height scale error, about 1% per 3 K | shows by itself when the flight uses a sounding |
| After apogee | the point-mass axis flips down, so the sign of `f_x sin(el)` is wrong | the loop ends at the estimated apogee (E) |

**Tests**
1. Scalar constant with prior `P0` and n readings: variance `1/(1/P0 + n/R)`, mean equals the
   precision-weighted average.
2. `predict` with no noise equals constant-acceleration motion, exactly.
3. Joseph: after 1e4 updates with `R` = 1e-12, `P` is symmetric and its no eigenvalue is
   below `-1e-12` times the largest.
4. Consistency: 200 seeded runs from the matched model give a mean squared normalised error
   `e' P^-1 e` near 3 (accept 2.5 to 3.5; a prototype gave 2.97).
5. Constant bias 0.3 m/s^2: the estimate converges within 3 of its own standard deviations.
6. Fused speed error (RMS) is below both accelerometer integration and differentiated barometer.

<a id="c"></a>
## C. Air brakes

`ext` is the extension, 0 closed to 1 open. Every coefficient is on the **rocket's**
`S_ref` (`rocket.reference_area`). Data on the brake area: multiply by `A_brake / S_ref` first.

### C.1 Drag models (`models/aerodynamics/airbrake.py`)

| Registry name (family `airbrake_drag`) | Equation | Params |
|---|---|---|
| `constant` | `C_D = C_D0(M) + dC * ext` | `delta_cd` |
| `linearized` | `C_D = C_D0(M) + c(M, alpha) * ext` | `mach`, `slope`, optional `alpha` |
| `increment-table` | `C_D = C_D0(M) + c_a(M, ext)` | `mach`, `extension`, `increment` |
| `table` | `C_D = C_D(M, alpha, ext)`, replaces the body drag | `mach`, `extension`, `cd`, optional `alpha` |

`constant` scales with `ext` so that a moving brake does not jump; fully open it is the given number.
`increment-table` is the nonlinear option; it uses the same interpolator, so it costs about ten lines.

```python
class AirbrakeDrag(Protocol):
    depends_on_mach: bool
    def drag_coefficient(self, body_cd, flow: FlowState, extension) -> np.ndarray

class AirbrakeAero:                        # an AeroModel: the body plus a brake
    def __init__(self, body: AeroModel, brake: AirbrakeDrag)
    def coefficients(self, flow, controls) # controls.values["airbrake"]; missing = 0

class LinearizedAirbrake:                  # slope(mach, alpha): a table or your own formula
    def __init__(self, slope: Callable[[np.ndarray, np.ndarray], np.ndarray], depends_on_mach=True)
    @classmethod
    def from_config(cls, config) -> LinearizedAirbrake
def flat_plate_slope(brake_area, reference_area, plate_cd=1.28) -> float   # c = plate_cd A_b/S_ref
```

- Tables: `scipy.interpolate.RegularGridInterpolator`, linear, inputs clamped to the axes, lookup at
  `|alpha|`. Without `alpha` that axis is absent. Axes strictly increasing, at least 2 nodes.
- `params` allows only flat lists, so a 2D/3D table is flat with the **last axis fastest**, order
  `(mach, alpha, extension)`. The length must equal the product of the axes, else `ConfigError`.
- The point mass always has `alpha = 0`: the alpha axis is stored and tested, but a flight reads only
  its zero row.

### C.2 Extension dynamics (`models/actuation/rate_limited.py`, `control/held.py`)

The command is held between samples, and the brake moves to it at a limited speed. This is exact:

    ext(t) = ext_k + clip(cmd - ext_k, -r (t - t_k), +r (t - t_k)),     0 <= ext <= ext_max

```python
class RateLimited:                                  # pure
    def __init__(self, max_rate, lower=0.0, upper=1.0)
    def position(self, start, command, elapsed) -> np.ndarray
class HeldCommand:                                  # the only mutable piece
    def __init__(self, actuator, start=0.0)
    def set(self, t: float, command: float) -> None # starts from at(t), so ext is continuous
    def at(self, t: float) -> float
```

`ext` is a known function of time, so it is **not** an integrated state: the 7-number state stays,
and event bisection can ask for any time inside a step. The unused `ActuationModel` protocol changes
to the `position` signature; nothing uses the old one.

### C.3 The one drag path

`drag_from_models(atmosphere, aero, *, reference_area, extension=None)` fills
`ControlState({"airbrake": extension(t)})`, or the empty one it fills today. Nothing else computes
brake drag, and `DragFn` already receives `t`. `resolve_scenario_models` wraps the body in
`AirbrakeAero` only if the scenario has `[airbrake]`. The check "needs a speed of sound" must also ask
`brake.depends_on_mach`: probing with the brake closed would miss it.

| Phase | Behaviour |
|---|---|
| Rail and burn | the loop commands 0 until `start_time` (default: burnout). The drag path itself works there too |
| Coast | commanded by the controller |
| Estimated apogee | command 0, the brake closes at its rate |
| Under a parachute | brake drag (if still closing) adds to the canopy drag; the canopy is not affected |

**Tests**
1. `ext = 0`: the three increment models give exactly the body drag.
2. Linear: twice `ext` gives twice the increment. A table sampled from `C_D0 + c ext` agrees with
   `linearized` at and between nodes. Exact at nodes, clamped outside.
3. Vertical coast at constant density with a fixed `ext`: apogee
   `ln(1 + k v^2/g)/(2k)`, `k = rho S C_D/(2m)`.
4. Rate limit: 0 to 1 at 2 1/s takes exactly 0.5 s; reversal halfway is continuous; limits hold.
5. `[airbrake]` with constant atmosphere and a Mach table is refused before the run.

<a id="d"></a>
## D. Reaction wheels

A standalone rotation simulation. It is not coupled to the point-mass flight, which has no attitude.

### D.1 Variables and signs

- Wheel `i` spins about the unit vector `a_i`, fixed in rocket axes. `J_i` is its spin inertia.
- `Omega_i`: wheel speed **relative to the body**, what a tachometer reads.
- `h_i = J_i (Omega_i + a_i . omega)`: absolute angular momentum of the wheel about `a_i`. This is
  the state, so `Omega_i = h_i / J_i - a_i . omega`.
- `tau_i`: net torque **on the wheel** along `+a_i`. The body feels `-tau_i a_i`.
- The user gives `inertia` = whole vehicle with the wheels locked (the CAD value). The equations use
  `I_b = inertia - sum J_i a_i a_i'`, so the wheel spin inertia is not counted twice.

### D.2 One wheel, one axis (first)

    dtheta/dt = omega        I_b domega/dt = M_ext - tau        dh/dt = tau

Total momentum `I_b omega + h` changes only through `M_ext`. From rest, spinning the wheel to
`Omega` turns the body at `omega = -J Omega / inertia`.

### D.3 n wheels, free body

With `A = [a_1 ... a_n]` (3 x n), in rocket axes:

    I_b domega/dt = M_ext - A tau - omega x (I_b omega + A h)
    dh/dt = tau
    dq/dt = 1/2 q (x) (0, omega)

The gyroscopic term of the wheels is `- omega x (A h)`. Check: the total momentum in rocket axes is
`H = I_b omega + A h`, and `dH/dt + omega x H = M_ext` gives exactly this. `dh_i/dt = tau_i` is exact
for a symmetric wheel. Inertia is constant during a run.

### D.4 Wheel motor and allocation (`models/actuation/reaction_wheel.py`)

    tau_i = u_i - c_i Omega_i                          (motor torque minus viscous friction)
    |u_i| <= u_max, and when u_i speeds the wheel up:
    |u_i| <= u_max * clip((Omega_max - |Omega_i|) / (0.05 Omega_max), 0, 1)

The motor loses its torque over the last 5% of the speed range. This is continuous, so RK4
does not chatter at the limit, provided `dt < J 0.05 Omega_max / u_max` (refuse a larger step). Friction acts between wheel and body, so it conserves momentum.

Allocation: a wanted body torque `M_c` needs `-A u = M_c`, so `u = -pinv(A) M_c`: the smallest wheel
torques that do it. With fewer than 3 independent axes the part that cannot be made is dropped.

**Saturation.** If a wheel asks for more than `u_max`, all are scaled by one factor: the torque gets
weaker but keeps its direction. A wheel at its **speed** limit gives no more torque that way, so its
share is lost and a steady external torque then turns the body. Only an external torque can unload it.

```python
@dataclass(frozen=True)
class Wheel:  inertia; max_torque; max_speed; friction=0.0; axis=(1.0, 0.0, 0.0)  # axis normalised
def motor_torque(wheels, command, wheel_speed) -> np.ndarray          # limits applied, (n,)
def allocate(wheels, body_torque) -> np.ndarray                       # (3,) -> (n,), direction kept

# dynamics/rotational.py   (pure equations)
def one_axis_rates(omega, wheel_torque, body_inertia, external_torque=0.0)
def rigid_body_rates(q, omega, h, wheel_torque, body_inertia, axes, external_torque)
def total_momentum_ned(q, omega, h, body_inertia, axes) -> np.ndarray
# dynamics/attitude.py gains quaternion_rate(q, omega); it already has R(q)

# simulations/rotation.py
def run_one_axis(inertia: float, wheel, t_grid, command, *, rate0=0.0, external_torque=None)
def run_rotation(inertia, wheels, t_grid, controller=None, *, attitude0, rate0, wheel_speed0=None,
                 gyro=None, external_torque=None) -> RotationResult   # t, attitude, rate,
                                                        # wheel_speed, wheel_torque, momentum_ned
```

`command(t, measured_rate) -> u`; `controller(t, measured_rate) -> M_c (3,)`. Both are called once per
grid point and held over the step. The measured rate is `gyro.measure(omega)`, or the truth if `gyro`
is None, so the controller never sees the true state when a gyro is given. The quaternion is
normalised after each step. Demo controller, in the docstring: `lambda t, w: -k * w`.

**Tests**
1. One axis, no external torque, friction on: `I_b omega + h` constant to 1e-12 (relative).
2. From rest to `Omega`: `omega = -J Omega / inertia`. A positive command gives a negative `omega`.
3. Skew wheels, random state, `M_ext = 0`, motors running: the momentum **in NED** is constant in
   size and direction to 1e-9. Dropping or flipping `omega x A h` breaks this.
4. Sign of the gyroscopic term: symmetric body, frictionless wheel on its axis, constant `h`: the
   sideways rate turns about `+x_r` at `lambda = ((I_a - I_t) p + h) / I_t`, where `I_a` is the axial
   entry of `I_b` (checked against RK4: agrees to 1e-11).
5. `run_rotation` with one wheel on `x_r` and spin only about `x_r` equals `run_one_axis`.
6. Allocation: 3 orthogonal and 4 pyramid wheels return `-A u = M_c`. When limited, `-A u` is parallel
   to `M_c`. Speed limit: `Omega` stays below `Omega_max`, then the body accelerates at
   `M_ext / inertia`.

<a id="e"></a>
## E. The loop

    sample -> sensors -> VerticalFilter -> controller -> HeldCommand -> drag (A, B, C connected)

### E.1 How it enters the flight

`make_step_grid` already puts every control sample on a grid point. So the loop needs one hook,
called at the **start of a step and never inside it**:

```python
# simulations/march.py
@dataclass(frozen=True)
class StepStart:
    t: float; y: np.ndarray; on_rail: bool              # y is (1, 7)
    acceleration: Callable[[], np.ndarray]              # true dv/dt, from the rail or free RHS
march(..., before_step: Callable[[StepStart], None] | None = None)

# in run(), before self._step(...):
if self.before_step is not None:
    self.before_step(self._step_start(step, t_lo))
```

- **Held command:** it changes only at grid points. All RK4 stages, canopy pieces and bisection
  trials of a step see the same `ext(t)`, so trying a step twice gives the same answer.
- **Events inside a step** (apogee, canopy, touch-down) cut the step as today. The command stays held
  across the cut, and the controller first sees the effect at its next sample.
- The brake may reach its command inside a step. That is a kink in the drag, not a jump; its error is
  second order in the step and small. We do not cut the step for it.
- `acceleration()` uses the same RHS as the flight, with the canopies open now. Held on the rail it is
  0, so the accelerometer correctly reads `g sin(el)` on the pad.
- **No control:** `before_step` and `extension` are None, the same code path and the same bits.

### E.2 `simulations/control_loop.py`

```python
Controller = Callable[[VerticalEstimate], float]       # wanted extension
class VerticalSensing:                                 # the only part that touches the truth
    def estimate(self, start: StepStart, tick: int) -> VerticalEstimate
class FlightControl:
    def __init__(self, controller, brake: HeldCommand, rate_hz, start_time, sensing)
    def before_step(self, start: StepStart) -> None
    def histories(self, t: np.ndarray) -> dict[str, np.ndarray]        # (1, K) each
run_flight(..., control: FlightControl | None = None)
```

One tick `k` (when `t >= k / rate`, tolerance 1e-9 s):
1. Read the accelerometer. Predict from tick `k-1` with the **mean** of the last two readings: second
   order, where holding the old reading would lag in the burn.
2. If the barometer is due, update with it. Its rate must divide the loop rate, else `ConfigError`.
   `p_pad` is the mean of 100 readings taken on the pad at rest.
3. If `t >= start_time` and the loop has not ended: `brake.set(t, controller(estimate))`.
4. The loop ends for good at the first tick after `start_time` with estimated speed <= 0: command 0,
   estimates NaN from then on. It is decided on the estimate, not on the true apogee.

No computing delay: the command of a sample acts from that sample on.

The histories go into `Trajectory.aux` (needs no change to the result types): `airbrake_extension`,
`airbrake_command`, `estimated_height`, `estimated_speed`, and the raw readings `barometer_pressure`
and `accelerometer`, NaN where nothing was read.

A flight with control is one member: `n_members > 1` raises `ConfigError`. Monte Carlo already runs
one flight per sample. **For that branch:** it must give each sample its own `scenario.seed`,
otherwise every sample gets the same sensor noise.

### E.3 Demo controller: target apogee (`control/target_apogee.py`)

```python
def coast_gain(v, k, g) -> float                 # ln(1 + k v^2/g)/(2k);  v^2/(2g) as k -> 0
@dataclass(frozen=True)
class CoastModel:                                # what the flight computer knows
    mass; reference_area; gravity; max_extension
    density(height), speed_of_sound(height), drag_coefficient(mach, extension)   # callables
class TargetApogee:
    def __init__(self, target_height: float, model: CoastModel)
    def __call__(self, estimate: VerticalEstimate) -> float
```

It finds the opening that, if held, ends exactly at the target, so there is no gain to tune:
1. If `h + v^2/(2g) <= target`: 0. If `h >= target`: fully open.
2. Solve `h + coast_gain(v, k, g) = target` for `k` (`brentq`; the gain falls steadily with `k`).
3. `C_D = 2 m k / (rho S_ref)`, then invert `C_D(M, ext)` on 21 values of `ext` with `np.interp`,
   which also clamps. The brake drag must grow with `ext`; checked when the model is built.

Simplifications: vertical coast, density and Mach frozen at their present values, rate limit ignored.
The drag is therefore overestimated early, and the brakes open a little late; each new sample
corrects it. The apogee can only be lowered, and only as far as full brakes allow.

### E.4 Scenario

```toml
[airbrake]                       # optional, like [recovery]
max_rate = 2.0                   # of full travel, per second
max_extension = 1.0
[airbrake.drag]
name = "linearized"
params = { mach = [0.0, 0.6, 0.9], slope = [0.35, 0.40, 0.55] }

[control]
law = "airbrake-target-apogee"   # or "airbrake-fixed" (gains.extension), or "open-loop" (no loop)
sample_rate_hz = 50.0
gains = { target_apogee = 1000.0 }       # m above the pad; optional start_time (s)
[control.barometer]
noise_std = 8.0                  # Pa
sample_rate_hz = 25.0
[control.accelerometer]
noise_std = 0.5
bias_std = 0.3
```

- A missing sensor block means an ideal sensor. `airbrake-fixed` uses no sensors.
- `[control]` already exists and is required; nothing reads it today. `open-loop` keeps meaning "no
  control". `sensor` becomes optional. With an `airbrake-*` law, any `sensor` other than `ideal` and any
  `actuator_limits` raise an error instead of being ignored.
- An unknown `law` raises an error. Today any string passes, so a scenario with an invented law stops
  running until it says `open-loop`.
- With a law active the grid uses `control.sample_rate_hz`; a different
  `integration.control_sample_rate_hz` is an error.
- Errors: a brake law without `[airbrake]`; a barometer with an atmosphere that has no pressure.
- Your own controller: pass any callable through `run_flight(control=FlightControl(...))`.

**Tests**
1. No control: the trajectory is identical (`np.array_equal`) with and without `[airbrake]` (an
   increment model, law `open-loop`), and to a run on the previous commit.
2. Ideal sensors, vertical launch: apogee within 0.5 m of a reachable target (a throwaway prototype of
   the coast gave 0.001 m; with 10 degrees of tilt it fell up to 0.8 m short). Unreachable low target:
   same apogee as brakes fully open from burnout. Target above the free apogee: never opens.
3. Isolation: replace the sensing by one with fixed wrong numbers; the commands follow them.
4. Between samples the command is constant; halving `max_step` at the same loop rate and seed gives the
   same readings to rounding on the pad and changes the apogee by less than 0.1 m.
5. Noisy sensors, 20 seeds: the mean apogee error is within 1% of the target.
6. Canopy at apogee plus brakes: the events are in the right order and the run lands.

<a id="f"></a>
## F. Small flight features

**F1 Rail friction.** `site.rail_friction = 0.0` (mu). `F_perp = F - (F.e) e`, `N = |F_perp|`,
`m dV/dt = F.e - mu N sign(V)`. On the pad the rocket stays held while `F.e <= mu N`, so it does not
chatter at lift-off. Files: `dynamics/rail.py`, `config/site.py`; passed through `FlightModels`.
Tests: constant thrust and mass, vacuum: exit speed
`sqrt(2 L (T/m - g sin el - mu g cos el))`; vertical rail: no effect; `mu = 0`: bitwise as before;
thrust between the two thresholds: stays on the pad.

**F2 Pressure-corrected thrust.** `motor.reference_pressure` (Pa, optional). If present, thrust is
`T(t) + A_e (p_ref - p_a(altitude))` while burning, by the existing `PressureCorrectedThrust` over
`ThrustCurve` with `motor.nozzle_exit_area`. New optional field `ForceSources.thrust_at_altitude(t,
altitude)`, used instead of `thrust(t)` when set; existing callers do not change. Refused if the
atmosphere gives no pressure. Tests: at `p_ref` no change; at 5 km the extra force is
`A_e (p_ref - p_a)`; exactly 0 after burnout.

**F3 Propellant use from the curve.** `motor.propellant_use = "constant-rate"` (default) or
`"thrust-curve"`. Uses `FromCurveMass` with `Isp = I_tot / (g0 m_p)`, `I_tot` = exact integral of the
interpolated curve over `[0, burn_time]`; flow is 0 outside. No new number to enter, and all the
propellant is used. The flow follows the **uncorrected** curve, also with F2. Tests: constant thrust
equals `constant-rate`; burnout mass equals dry mass; half the impulse has burnt half the propellant.

**F4 A step ending exactly at burnout.** Cause of the 0.4 g in the backlog, now confirmed: the flow is
on at `t = burn_time` inclusive, so the first RK4 stage of the step *starting* there still burns,
`mdot dt / 6` too much (0.25 kg/s, 0.01 s: 0.417 g). It happens even when burnout is on the grid, so a
grid point alone does not fix it.
- `make_step_grid(..., extra_points=())` adds the burnout; a boundary within 1e-9 s is replaced by it.
- `march(..., jump_times=())`: a step that ends at a jump is integrated to `t - 1e-12`, one that
  starts there from `t + 1e-12`. Each step then sees one side of the jump only. The `due` window of a
  delayed canopy starts 2e-12 s earlier, so none can fall in the gap.
- This **changes every flight slightly** (apogee about 0.3 ms later at 0.01 s steps). It is a bug fix and
  is always on. Tests: burnout mass equals dry mass to 1e-9 kg for any step, burnout on or off the
  grid; exactly one sample at burnout.

**F5 Leftovers.**
- D6: a member on the ground that the forces do not lift, but with horizontal speed, **lands** there
  (`ground_impact`, its present speed) instead of being frozen. At zero speed it is held, as now. The
  existing strict xfail test becomes the test.
- D7: `impact(trajectory, ground_height=None, landings=None)`: where a landing is given it is used, so
  the answer is exact; without it the docstring says "estimate, poor when a canopy opens just before
  touch-down". The xfail test passes `result.landings`.

<a id="g"></a>
## G. Defaults chosen

| DEFAULT | Why |
|---|---|
| The accelerometer is the filter input, not a measurement | 3 states, no thrust or drag model inside the filter |
| Bias is a filter state | it is the main error of a cheap sensor, and the barometer reveals it |
| One-axis accelerometer along the rocket, fixed assumed tilt | without attitude nothing better is honest |
| Brake position is a formula, not a state | exact; leaves state, events and results alone |
| `constant` also scales with `ext` | no jump while the brake moves |
| Controlled flight: one member | per-member commands would complicate `march`; Monte Carlo does not need them |
| Loop from burnout to the estimated apogee | brakes in the burn are rarely allowed, and the descent breaks the filter's sign |
| Controller solves for the opening | nothing to tune |
| Histories in `Trajectory.aux` | the parallel branch is editing the result types |
| Wheel inertia input "wheels locked" | it is the value CAD gives |
| Motor torque fades near top speed | smooth for RK4, and close to a real motor |
| Torque limit scales all wheels together | keeps the torque direction |
| F4 always on | it is a defect, not an option |

<a id="h"></a>
## H. Left out

- Sensor delay, bias drift, scale factor, saturation, transonic port error, GPS, magnetometer.
- Attitude estimation (extended filter); any coupling of wheels or gyro to the flight (needs 6DOF).
- Wheel unloading, Coulomb friction, imbalance; wheels in scenario files.
- Brake lift and moments, brake lag other than the rate limit.
- The 2D point-mass controller (later wish). It fits this loop: a new `Controller` and a wider
  estimate, with the force entering through `extra_forces`.
- LaTeX text and `api.py` / console exports: after the parallel branch is merged.

<a id="i"></a>
## I. Work split

| Slice | Content | Source files | Depends on | parallel_safe |
|---|---|---|---|---|
| CTL-0 | Layer table, empty packages, layering test | `tools/layers.py`, `tests/test_layering.py`, `__init__.py` of `estimation/`, `control/`, `models/sensors/`, `models/actuation/` | - | false, first |
| CTL-1 | A Sensors | `config/sensors.py`, `models/sensors/*` | 0 | true |
| CTL-2 | B Estimation | `estimation/*` | 0 | true |
| CTL-3 | C Brakes: models and rate limit | `config/airbrake.py`, `models/aerodynamics/airbrake.py`, `models/actuation/rate_limited.py`, `control/held.py`, `models/registry.py`, `models/protocols.py`, `tests/unit/models/test_registry.py` | 0 | true |
| CTL-4 | D Wheels | `models/actuation/reaction_wheel.py`, `dynamics/rotational.py`, `dynamics/attitude.py`, `simulations/rotation.py` | 0 | true |
| CTL-5 | F Flight features | `config/site.py`, `config/motor.py`, `dynamics/rail.py`, `dynamics/translational.py`, `numerics/grid.py`, `metrics/impact.py`, `simulations/{march,flight,scenario_models}.py`, `tests/unit/test_qa_descent.py` | 0 | true |
| CTL-6 | E Loop, drag path, scenario | `control/target_apogee.py`, `simulations/control_loop.py`, `config/{control,scenario}.py`, `simulations/{march,flight,scenario_models}.py` | 1, 2, 3, 5 | false |

Each slice adds its own new test files; only the existing test files listed are edited. Everyone is a
`developer`. Each slice reads its own lettered section plus section 0; CTL-6 also reads C.2 and C.3.

Two developers, after CTL-0:
- **Dev 1:** CTL-5, then CTL-2.
- **Dev 2:** CTL-1, then CTL-3, then CTL-6 (once CTL-5 and CTL-2 are merged).
- CTL-4 goes to whoever is free: nothing depends on it. Build D.2 and its tests before D.3.

Merge risk with the Monte Carlo branch: `simulations/flight.py` only, if it edits it. CTL-5 and
CTL-6 each add a few keyword arguments there.
