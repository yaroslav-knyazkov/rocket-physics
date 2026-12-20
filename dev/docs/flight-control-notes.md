## Кратко (RU)

- Заметки по слайсам CTL-5 (мелкие возможности полёта) и CTL-6 (контур управления в полёте).
- CTL-5 готов: трение на направляющей, коррекция тяги по давлению, расход топлива по кривой тяги,
  шаг, не сжигающий топливо после выгорания (слегка меняет все полёты), посадка движущегося по земле
  тела, точный `impact(..., landings=...)`, длительность полёта в сценарии `integration.duration`.
- CTL-6 готов: задачи со своей частотой старта (`rate_hz`) и задержкой результата (`latency`),
  датчики -> фильтр -> регулятор -> привод, регулятор апогея, `StartAhead`, привод как внешняя сила
  точечной массы, подключение в сценарии, свой регулятор и привод через `run_flight_from_scenario`.
  Демо-пример и Монте-Карло с управлением по решению пользователя НЕ делались.
- Полный прогон: 1246 тестов зелёные, ruff чист, mypy только известная ошибка barrowman.py:96.

## CTL-5 Small flight features

- F1 `site.rail_friction` (mu, default 0): `dynamics/rail.py::make_rail_rhs(..., friction)`; sliding
  friction `mu N` against the motion, at rest it cancels the push along the rail up to `mu N`
  (no chatter at lift-off). `mu = 0` is bitwise the old flight.
- F2 `motor.reference_pressure` (optional): `ForceSources.thrust_at_altitude(t, altitude)` replaces
  `thrust(t)` when set; built in `scenario_models._thrust_at_altitude` from `ThrustCurve` +
  `PressureCorrectedThrust`. Refused (`ConfigError`) if the atmosphere has no pressure.
- F3 `motor.propellant_use = "constant-rate" | "thrust-curve"`: `FromCurveMass` with
  `Isp = I_tot / (g0 m_p)`, `I_tot` exact (trapezoid on the nodes of the piecewise-linear curve).
  The flow follows the uncorrected curve.
- F4 burnout step: `make_step_grid(..., extra_points)` and `march(..., jump_times)`; a step that ends
  at a jump stops 1e-12 s before it, one that starts there begins 1e-12 s after. `run_flight` uses
  `burnout_time` as the jump, `run_flight_from_scenario` adds the burn time to the grid. The window
  of a delayed canopy (`Deployment.due`) starts 2e-12 s earlier so the gap loses nothing.
- F5: D6 a moving member on the ground now lands (its present speed); D7 `impact(..., landings=)`
  is exact where a landing is given. Both xfails are now ordinary tests.
- `integration.duration` (default 120 s) replaces the fixed duration; the keyword
  `flight_duration_s` of `run_flight_from_scenario` still overrides it.

### Size of the F4 shift

| Scenario | Before | After |
|---|---|---|
| plain vertical flight, 6 kg, 0.5 kg/s for 2 s, 300 N, step 0.01 | apogee 498.3384 m, final mass 4.999167 | 497.4224 m, 5.000000 (-0.92 m) |
| same, step 0.05 / 0.1 | 502.0126 / 506.6194 m | 497.4224 / 497.4126 m |
| `tests/data/demo_rocket.toml`, step 0.01 | apogee 158.74900852 m | 158.74906214 m (+5e-5 m) |
| same, landing speed at 0.1 s step | 33.44652 m/s | 33.44990 m/s; now equal to the 0.01 s step value to 1e-6 |
| `examples/demo_rocket.toml`, step 0.01 / 0.05 | 1968.4546 / 1968.2619 m | 1968.5023 / 1968.5009 m |

The extra propellant was `mdot dt / 6` per flight (0.83 g in the first row). The dependence of the
apogee on the step shrank from 8 m to 0.01 m in the first row. Four frozen-number tests were updated
(`test_flight_scenario`, `test_flight_recovery_scenario`, `test_qa_descent`).

CTL-5 is done and green (rail friction, motor options, burnout step, grid, descent leftovers).

## CTL-6 The control loop in the flight

Scope change from the user: no `examples/demo_airbrake.py`, no Monte Carlo with control (no metric
of apogee error, no spread comparison); no code of the Monte Carlo branch touched.

### Parts

- `control/tasks.py`: `Task(name, rate_hz, run, publish, latency, start_time)` and `Scheduler`.
  `rate_hz` is how often a task STARTS, `latency` how long its result takes. A 10 Hz task with
  0.25 s latency would start every 0.1 s, but it never computes twice at once: it starts at 0, 0.3,
  0.6 and its results arrive at 0.25, 0.55, 0.85; the starts at 0.1, 0.2, 0.4, ... are skipped
  (no queue, the next start takes the newest data).
  All times are known before the flight (`Scheduler.times`) and go onto the step grid.
  At equal times: results arrive, then tasks start in list order.
- `control/target_apogee.py`: `coast_gain`, `CoastModel`, `coast` (closed form of the frozen-drag
  coast), `TargetApogee`, `StartAhead`.
- `actuators/point_mass.py`: `point_mass_force(actuator, surroundings, atmosphere)` makes any
  `Actuator` one of the existing `extra_forces`; refuses `makes_moment` (ConfigError) and an
  actuator with a state. `VehicleState.mass` is NaN there (an extra force does not see the mass).
- `simulations/march.py`: `StepStart` and `march(..., before_step=)`, called once at the start of
  every step; `acceleration()` is the true `dv/dt` of the flight's own RHS (0 held on the pad).
- `simulations/control_loop.py`: `VerticalSensing` (the only reader of the truth), `FlightControl`
  (tasks: accelerometer, barometer, controller; the filter is fed by the sensor tasks; the controller
  sees a `VerticalEstimate`). The loop ends for good at the first controller start with an
  estimated speed <= 0: command 0 once, estimates NaN in the log.
- `simulations/scenario_control.py`: scenario -> `FlightControl`; your own controller and actuator
  replace the law's (`run_flight_from_scenario(scenario, registry, controller=..., actuator=...)`,
  or `run_flight(..., control=FlightControl(...))`; docstrings of the two modules show it).
- `config/control.py`: laws `open-loop`, `airbrake-fixed`, `airbrake-target-apogee` (unknown law is
  an error), `latency`, `start_ahead`, `[control.barometer]`, `[control.accelerometer]`
  (`SensorSpec`, own `sample_rate_hz`). `config/scenario.py`: optional `[airbrake]`.
- `presentation`: `FlightInfo.info_control()` / `data_control()`.

```toml
[control]
law = "airbrake-target-apogee"
sample_rate_hz = 20.0      # a new computation STARTS this often
latency = 0.3              # and its result reaches the brake this many seconds after it started
start_ahead = false        # true: the controller is given the estimate coasted forward by latency
gains = { target_apogee = 1950.0 }     # m above the pad; optional start_time (default: burnout)
[control.barometer]
noise_std = 8.0            # Pa
sample_rate_hz = 25.0      # default: the controller's rate
[control.accelerometer]
noise_std = 0.5
bias_std = 0.3
```

### Numbers (demo rocket, vertical, still ISA air, free apogee 2084.2 m, target 1950 m, step 0.05 s)

| Run | Apogee error |
|---|---|
| ideal sensors, 50 Hz | 0.00 m |
| noisy sensors (8 Pa, 0.5 m/s^2 + 0.3 bias), 20 Hz | -0.28 m |
| 5 Hz, latency 0.5 s: without / with StartAhead | +0.17 / 0.00 m |
| 10 Hz, latency 0.3 s: without / with StartAhead | 0.00 / 0.00 m |
| 20 Hz, latency 0.3 s: without / with StartAhead | 0.00 / 0.00 m |

(Ideal-sensor rows re-measured with `MIN_HEIGHT_STD = 1e-3`; before F2 they were +0.09, +0.85/+0.60, +0.09/+0.04, -0.33/-0.28.)
| target 1000 m (unreachable) | same apogee as brake fully open from burnout (0.5 m) |
| target 2500 m (above the free apogee) | brake never opens, apogee equals the free one |

The delay matters little in THIS test only, because the controller solves for the opening again at
every start: the target is gentle (134 m below the free apogee), so a late command is corrected by the
next. QA (qa-report-control.md, 6d-f) ran tighter targets: target 1850 m (free 2084 m), error 2.2 m
with no latency, 15.9 m with 0.5 s, 9.7 m with 0.5 s and StartAhead; for 1975 m the latency costs
nothing. So the delay matters when the target needs most of the brake. 10 noisy seeds: mean error
within 1 % of the target.

### Defaults chosen (the user was asleep)

- Filter `acceleration_std = hypot(accelerometer noise_std, 0.3)`; initial bias spread
  `hypot(bias_std, |bias|)`; assumed tilt = rail elevation; `g = 9.80665` in the filter.
- `p_pad` = mean of 100 barometer readings on the pad (drawn from the barometer's own stream).
- Sensor streams: `sensor_rng(scenario.seed, "accelerometer" | "barometer")`.
- The controller starts at `gains.start_time`, default the burn time; the dry mass is the mass of
  the coast model.
- The barometer filter update first brings the filter up to its time with the newest acceleration;
  the filter predicts at every accelerometer reading with the mean of the last two.
- A user controller with the law `open-loop` still runs the loop (passing one is the request).
- `integration.control_sample_rate_hz` different from `control.sample_rate_hz` is an error with a law.
- `control_command`, `estimated_height`, `estimated_speed`, `airbrake_extension` are in
  `Trajectory.aux` at the value of the start of the step that begins at the sample.

### Deviations from the spec text

- No rule "barometer rate divides the loop rate": the tasks are independent now (K).
- Raw readings (`barometer_pressure`, `accelerometer`) are not logged.
- Log names: `control_command` instead of `airbrake_command` (any actuator can be commanded).
- `airbrake-fixed` also runs the (ideal) sensors, so it needs an atmosphere with pressure, like
  the target law. The spec said it uses none.
- `VehicleState.mass` is NaN for a point-mass actuator (`extra_forces` do not get the mass). An
  actuator that needs the mass cannot use the wrapper until `ExtraForce` carries it.
- `flight_history` (aero history of the console output) does not include the brake drag.
- StepStart carries `on_rail` as an `(N,)` array and `y` as `(N, 7)`; only one member is allowed
  with a loop.
- The estimate logged at a sample is the filter's state at its last update, not coasted to the
  sample (logging must not change the filter).

### Open questions

- (answered below, "Follow-ups") Should `ExtraForce` get the mass, so actuators may use it?
- Random latency from the run seed (spec K: "can come later").
- A loop run costs about 3 ms per event on top of the flight: a 100 Hz sensor makes a flight take
  about 16 s at 0.05 s steps (the tests use 20 Hz sensors where they can).

## Follow-ups: full state for the actuator, actuator force in the history, speed

### 1. The actuator gets the mass and the air

- `ExtraForce` is now `extra(t, step, pos, vel, mass, air)`. `air` is `translational.Air`
  (`altitude`, `v_rel`, `speed`, `state`), worked out once per force evaluation in `total_force`.
- `ForceSources.atmosphere` (an `AtmosphereModel`) replaces `air_density`; `run_flight(atmosphere=...)`
  likewise. The canopy takes its density from `air.state`. `ForceSources.drag_in_air(state, speed)`,
  if given, replaces `drag` so the body does not ask the atmosphere again
  (`BodyAero.drag_in_air`; the scenario flight uses it). The `drag(t, altitude, speed)` of a plain
  `run_flight` call is unchanged.
- `point_mass_force(actuator)` takes no surroundings or atmosphere any more: it builds
  `VehicleState` from `air` and `mass` (mass is no longer NaN). It needs the flight to have an
  atmosphere (`ModelError` if not). A flight without extras is bitwise the old one.
- `thrust_at_altitude(t, altitude)` still asks the atmosphere itself (only with `reference_pressure`).

### 2. The actuator force in the history

- `FlightControl.force` wraps the actuator's force and logs its size at the first stage of each
  step (the stage at the sample time): `trajectory.aux["actuator_force"]`, `(1, K)`, in N, with the
  same "value at the start of the step from the sample" rule as the other control logs.
- `FlightHistory.actuator_force` (zero without control) and an "Actuator" column in `info_aero`.
  The total is `drag + chute_drag + actuator_force` (for a brake, the brake drag). Test: `m a`
  equals `m g + drag + actuator_force` within 1 % along the coast of a braked flight.

### 3. Speed (trajectories bitwise identical, `np.array_equal` on `y`, `t` and every `aux`)

Best of 3, this machine, `bench.py` in the scratch dir; demo = `examples/demo_rocket.toml` as is;
controlled = demo vertical, still air, brake, law `airbrake-target-apogee` 20 Hz, accelerometer
100 Hz, barometer 25 Hz, step 0.05 s, 30 s; pressure = demo with `motor.reference_pressure`.

| Flight | Before | After |
|---|---|---|
| demo | 3.04 s | 2.31 s |
| controlled (100 Hz accelerometer) | 13.85 s | 6.95 s |
| demo with reference pressure | 3.96 s | 2.97 s |

What paid:
- the air once per force evaluation (above): about 2.6 atmosphere calls became 1.3 in the controlled flight;
- the canopy term is skipped while no canopy is open (`chute_cd_area.any()`);
- `Isa.state` loops over the layers the heights are in (`np.unique`), not over all eight;
- `ProfileWind` does not interpolate a component that is zero everywhere (Down);
- `AirbrakeActuator.loads` returns zero at once for a closed brake: this was the largest single gain
  in the controlled flight (the drag table is a scipy `RegularGridInterpolator`, 170 us a call).

Not done: replacing the table interpolator by `np.interp` (about -25 % more in a controlled flight,
but not bitwise the same), a scalar path for N = 1, the pressure of `thrust_at_altitude` taken from
`air.state`.
