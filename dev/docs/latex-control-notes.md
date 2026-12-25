## Кратко (RU)

- Отчёт `dev/docs/latex/` дополнен работой последних дней: датчики, оценка состояния (фильтр Калмана),
  приводы (воздушный тормоз, маховики), контур управления, Монте-Карло, мелкие возможности полёта и
  вопрос про систему отсчёта на краю атмосферы. Структура пользователя сохранена.
- Новое: раздел "Estimation and control" (два файла в `control/`), файл `analysis/montecarlo.tex`,
  подраздел "Actuators" в динамике, "Air brake drag" в аэродинамике, "A jump inside a step" в численных
  методах, "The velocity of the air at the edge of the atmosphere" в системах отсчёта.
- Устаревшие `\notsim` / `\reservedfamily` исправлены (датчики, приводы, ветер, парашют, рельс, ISA, тяга,
  рельеф, интегрирование, таблица моделей, список задач).
- Новые уравнения с метками `eq:*` помечены `\notsim{coded, but not cited by the code yet}`: иначе
  `tests/test_model_docs.py` падает, пока в коде нет строк `Implements:`. Список нужных строк ниже.
  Когда строка добавлена, маркер надо снять.
- PDF не собирался (LaTeX не установлен). Проверки: текстовые + численные (скрипты вне репозитория).
  `tests/test_model_docs.py` и `tests/test_layering.py`: зелёные.
- Решения для пользователя и найденные расхождения (в обе стороны) ниже.

# LaTeX report, control pass (2026-12-20)

Sources used, in order: the code in `src/rocket_physics` (including the uncommitted edits of the other
developer: `Air`, mass given to an actuator, closed brake skipped: none of them changes a statement in
the report), `flight-control-notes.md`, `control-notes.md`, `monte-carlo-notes.md`,
`qa-report-monte-carlo.md`, `architecture-control.md` (J, K), `questions-for-report.md`,
`latex-interim-notes.md`. The user's own draft (`latex-v2`) was not read in this pass.

## What went where

| Topic | File | Label / anchor |
|---|---|---|
| Sensors: error of a reading, noise per reading, accelerometer (specific force, table of situations), barometer (pressure to height, metres per pascal), gyroscope | `models/sensors.tex` (rewritten, was a reserved stub) | `model:sensors:*`, `eq:sensors:reading`, `:specific-force`, `:baro-height`, `:baro-error` |
| Why fuse two sensors, Kalman predict/update in words then equations, the height/speed/bias filter with matrices, when it is wrong | `control/estimation.tex` (new) | `sec:control:estimation:*`, `eq:estimation:predict`, `:update`, `:vertical-model` |
| Control loop: tasks, rate against latency (timeline tables), slow algorithm (four measures), latency is a number, target-apogee law with derivation, test case, limits | `control/loop.tex` (new) | `sec:control:loop:*`, `eq:control:coast-gain`, `:coast-time`, `:drag-needed`, `:plan` |
| Actuators as adapters, rate-limited extension, reaction wheels (one, n, signs, gyroscopic term, saturation, allocation, momentum check) | `models/actuation.tex` (rewritten) | `model:actuation:*`, `eq:actuation:rate-limit`, `:wheel-body`, `:wheel-torque`, `:allocation` |
| Actuator loads as terms of Newton's law (brake force, wheel moment); `F_act`, `M_act` added to the force and moment sums | `systems/forces.tex`, `systems/flight.tex` (6DOF equation) | `sec:systems-actuators`, `eq:actuators:brake-force`, `:wheel-moment` |
| Air brake drag: constant, linearised, increment table, full table (as difference), reference area | `models/aerodynamics.tex` | `model:aerodynamics:airbrake`, `eq:aero:airbrake-models` |
| Monte Carlo: what varies, streams, mean/std/SE, ellipse, what the result does not tell | `analysis/montecarlo.tex` (new) | `sec:analysis:montecarlo:*`, `eq:montecarlo:std-error`, `:ellipse` |
| Rail friction (coded, with the rest rule) | `systems/rail.tex` | `sec:systems-rail:friction` |
| Pressure-corrected thrust (selectable, stops at burnout), propellant use from the thrust curve (selectable) | `models/thrust.tex` | `model:thrust:magnitude`, `:depletion` |
| Burnout as a jump: why a jump inside a step costs accuracy, the code's cure, numbers | `numerical/integration.tex` (new subsubsection) | `sec:numerical:jump` |
| Three time grids, control times on the grid | `numerical/sampled.tex` | `sec:numerical:sampled` |
| `v_air = Omega x r + v_wind` at the edge of the atmosphere, two-frame table | `systems/frames.tex` | `sec:systems-frames:air-edge` |
| Stale statements | `systems/terrain.tex`, `systems/parachute.tex`, `models/atmosphere.tex` (ISA), `models/aerodynamics.tex` (Mach table), `analysis/analysis.tex`, `numerical/states.tex`, `appendix/model-inventory.tex`, `backlog/backlog.tex` | -- |
| Notation | `appendix/conventions.tex`, `preamble.tex` (new nomenclature group I) | -- |
| Inputs | `main.tex` | sensors and actuation now `\input`; new section "Estimation and control"; `analysis/montecarlo.tex` |

## Decisions for the user

1. **New section "Estimation and control" (`control/*.tex`).** I did not put the filter and the loop under
   Models because `tools/check_model_docs.py` (assertion 3) matches every `models/<family>.tex` with a
   package `src/rocket_physics/models/<family>/`, and the filter and the loop live in `estimation/` and
   `control/`. A `models/estimation.tex` would fail the test. Alternatives: (a) keep as is; (b) move the two
   files under Analysis (then `sec:control` becomes a subsection); (c) keep the section and teach the checker
   about it. The old comment in `main.tex` says `systems/control.tex` was removed on 2026-12-02 by the user;
   this section is a new, larger thing, so please confirm.
2. **Sensors and actuation pages are now `\input`** (they were off, "pending a placement decision"). Placed
   after Atmosphere. `\reservedfamily` is now used by no page (macro kept: the checker greps for it).
3. **Labels with a `\notsim` marker that is not true.** Every new `eq:` label has
   `\notsim{coded, but not cited by the code yet}` because assertion 2 of the test needs either an
   `Implements:` line or a marker. This is the same device as the stage-4 pass. Cleaner end state: add the
   lines below and delete the markers (they are all the text `coded, but not cited by the code yet`).
4. **Symbol names.** Brake extension is `ext` (the user's own word), not a Greek letter. `c_a(M, ext)` of
   the user is `c_inc(Ma, ext)` in the report, because `a` is the speed of sound. Wheel speed `nu`, wheel
   momentum `h_w`, inertia `J_w`, wheel torque `tau`, body inertia without wheels `I_b`; latency `t_lat`.
   Filter quantities carry subscript f; measurement noise is `sigma_z`. New nomenclature group I,
   "Sensing, estimation, control and statistics".
5. **The test-case table** (apogee error against rate and latency) is reproduced from
   `flight-control-notes.md` as written. It shows that the delay hardly matters for that gentle target. The
   text says so and does not claim the start from the future helps much. A tighter target was never run.
6. **Sensor noise density rule** `sigma = d sqrt(f_s / 2)` is written as the standard rule, flagged as not
   checked against a data sheet.
7. **Weather-error numbers** (5 % height error for a day 15 K off the ISA, 100 m at 2 km) come from the
   hypsometric equation, not from a run. Marked in the text as an estimate. Please decide whether to keep.
8. **Reaction wheels vs the user's draft.** I did not read `latex-v2`; the to-do list says to compare.

## Wanted `Implements:` lines (file -> label)

| File (function) | Label |
|---|---|
| `models/sensors/noisy.py` (`NoisySensor`) | `eq:sensors:reading` |
| `models/sensors/quantities.py` (`specific_force`) | `eq:sensors:specific-force` |
| `estimation/pressure_height.py` (`isa_height`, and the line in `control_loop.py::_Estimator.barometer`) | `eq:sensors:baro-height` |
| `estimation/pressure_height.py` (`height_std`) | `eq:sensors:baro-error` |
| `estimation/kalman.py` (`predict`) | `eq:estimation:predict` |
| `estimation/kalman.py` (`update`) | `eq:estimation:update` |
| `estimation/vertical.py` (`VerticalFilter.predict`) | `eq:estimation:vertical-model` |
| `control/target_apogee.py` (`coast_gain`) | `eq:control:coast-gain` |
| `control/target_apogee.py` (`coast`) | `eq:control:coast-time` |
| `control/target_apogee.py` (`TargetApogee.__call__`) | `eq:control:drag-needed` |
| `models/actuation/rate_limited.py` (`RateLimited.position`) | `eq:actuation:rate-limit` |
| `actuators/reaction_wheels.py` (`state_rate`, `loads`) and `dynamics/rotational.py` | `eq:actuation:wheel-body`, `eq:actuators:wheel-moment` |
| `models/actuation/reaction_wheel.py` (`motor_torque`) | `eq:actuation:wheel-torque` |
| `models/actuation/reaction_wheel.py` (`allocate`) | `eq:actuation:allocation` |
| `actuators/airbrake.py` (`AirbrakeActuator.loads`) | `eq:actuators:brake-force` |
| `models/aerodynamics/airbrake.py` (four classes) | `eq:aero:airbrake-models` |
| `metrics/dispersion.py` (`statistics`) | `eq:montecarlo:std-error` |
| `metrics/dispersion.py` (`landing_scatter`) | `eq:montecarlo:ellipse` |
| (not coded, kept marked) | `eq:control:plan` |

Also, the `Docs:` lines of these files point at the wrong page and should be repointed: `estimation/kalman.py`,
`estimation/vertical.py`, `simulations/control_loop.py`, `control/target_apogee.py` (now
`control/estimation.tex` or `control/loop.tex`; today `models/sensors.tex` or `models/aerodynamics.tex`);
`actuators/airbrake.py` (`models/aerodynamics.tex`, section "Air brake drag", is right);
`models/thrust/pressure_corrected.py` and `models/mass/from_curve.py` cite line numbers of `thrust.tex`
that are wrong now and still say "no `Implements:` line"; `models/README.md` says there is no actuation or
sensors package. The word `Docs: ...sensors.tex` in `quantities.py` and `noisy.py` is right.

## Mismatches found

**Report was wrong or stale (fixed in the report):**

- Thrust: "the coded version also adds the correction after burnout" and "no run can select it". The code
  applies it only while the motor burns, and `motor.reference_pressure` + `nozzle_exit_area` select it
  (refused without an atmosphere pressure).
- Propellant flow from the thrust curve: "no run can select it". `motor.propellant_use = "thrust-curve"` does.
- Rail friction: "not coded". It is, with a rest rule (friction cancels the push up to `mu N`), and the
  report said static friction is not included; there is no separate static coefficient, but the rest rule exists.
- ISA: "coded up to 11 km, no run can select it". All layers to 84.852 km are coded, `isa` is registered,
  geopotential by default.
- Mach table: "the only atmosphere a run can select has no speed of sound, drag becomes NaN". The ISA is
  selectable; the constant atmosphere is refused before the flight.
- Terrain: "a run knows nothing about the ground; impact is read from the finished run". The run stops at
  flat ground (bisection); the `impact` metric exists; apogee is available above sea level and above the pad.
- Integration: "apogee is read from stored samples, no other event is found". Apogee, canopy opening and
  ground impact are events located by bisection; burnout is a jump handled on the grid.
- Parachute `\notsim`, inventory (thrust correction, flow from curve, ISA, wind row), to-do list (done items,
  console output, metrics, `Output` section), `states.tex`, `sampled.tex`.
- Sensors, actuation: reserved stubs. Stage "controller" in the to-do list.
- Newton's law and the moment sum had no actuator terms.

**Code or its docstrings differ from the physics or the report (not changed, `src/` is not mine):**

- The filter takes the accelerometer bias `b` (along the axis) as a vertical acceleration bias. The vertical
  effect is `b sin(el)`. Exact only for a vertical rail. Small, but a mismatch. In the text and the to-do list.
- `_Estimator` uses the rail elevation as the axis elevation all the time. In the simulator the point-mass axis
  follows the relative velocity, so the error is the angle between velocity and rail (estimated in the text:
  0.19 m/s2 at 5 degrees on a vertical rail with a reading of 50 m/s2, 0.75 to 0.94 m/s2 at an 80 degree rail).
  `acceleration_std >= 0.3` is only advice in `vertical.py`; the loop enforces it (`MIN_ACCELERATION_STD`).
- `docs` lines listed above.
- `target_apogee.py` docstring says the brakes "open a little late". The report says "the brake opens a little
  too little and the apogee is a little high": the same effect, said as a consequence of the frozen density.
- `models/aerodynamics/airbrake.py` says "linearized/table set `depends_on_mach = True` always". Not an error.

**Checked by running the code (scratch scripts, not in the repo):**

- `coast_gain` against a numerical integration of `dv/dt = -(g + k v^2)`: 2054.5602832746 vs 2054.5602832725;
  the `k -> 0` limit; `coast` (position and speed after 5 s) against the same integration (agree to about 1e-9 m).
- `VerticalFilter.predict` with a bias: height `11.00625`, speed `20.25`, equal to the exact kinematics.
- `height_std` for 8 Pa: 0.666 m at the pad, 0.811 m at 2 km, 1.977 m at 10 km (in the text: 0.67, 0.81, 2.0).
- Wheels: `dH/dt|body + omega x H` is 3e-17 for four skewed wheels with friction (so the sign of the reaction
  and of the gyroscopic term in the report equals the code); linearised transverse matrix equals
  `[[0, -lambda], [lambda, 0]]` with `lambda = ((I_a - I_t) p + h)/I_t`; one-wheel closed forms; allocation sign
  (`allocate` gives motor torque +0.01 for a wanted body torque -0.01); the rate limit (0.4, 0.9, 1.0, 0.4).
- Brake force: Down +20 N for an upward speed of 100 m/s (`q S dC_D` with the numbers given), sign against the
  motion; the full table gives increment 0 closed and 0.15 open for the test table.
- `Scheduler`: 5 Hz with 0.15 s gives starts 0, 0.2, 0.4 and results 0.15, 0.35, 0.55; 10 Hz with 0.25 s gives
  starts at 0, 0.3, 0.6 (skips between). Effective period `Dt ceil(L/Dt)`.
- Statistics: 1-sigma ellipse holds 39.3 %, 95 % at 2.4477 sigma (simulated: 39.5 % inside); std of std at N=150
  is 5.8 %; RK4 weights on a jump: 1/6 below the middle, 5/6 above, error at most 1/3 of a step's flow.

## Statements I could not verify

- Sensor noise density rule `sigma = d sqrt(f_s / 2)` (standard, not checked against a source in this pass).
- Temperature error of barometric height: 5 % for 15 K, 100 m at 2 km (hypsometric equation, not run).
- Flat-plate drag coefficient 1.28 for a plate across the flow (the code's default; no source cited in the code).
- "At 100 km the density is of the order of 1e-6 of sea level": from the US Standard Atmosphere, from memory.
  The code's ISA continues isothermally above 84.852 km, so it cannot be used to check it.
- Why the pre-fix burnout step burnt `mdot dt / 6` too much: my reading of the size (one RK4 sample with weight
  1/6 at the burn time). The developer notes give the amount, not the mechanism. The text says "evidently".
- The numbers of the integration table and of the control test case are copied from `flight-control-notes.md`.
  I did not rerun them.
- The statement that a real rail has a larger static than sliding coefficient (general physics).
- "Which effect a slow bias drift has on the filter" and "what the filter does with a scale error of the
  barometer": left as `\restodo`, not tested.
- Wheel text: no comparison with the user's draft.

## Checks of the text

- Environments and braces balanced in every `\input` file; no duplicate labels; every `\ref`/`\eqref` has a label;
  all `\nomenclature` calls have a group tag (new group I, defined in `preamble.tex`) and no entry is repeated;
  table rows have no more cells than columns; math `$` even in every file (script `texcheck.py` in the scratch folder).
- `tests/test_model_docs.py`: 20 passed; with `tests/test_layering.py`: 68 passed.
- Equations that a compiler would complain about were avoided where possible (`align` with `\nonumber` and a
  label replaced by `equation` + `aligned`). Not compiled: overfull lines and a few warnings are possible.
- `src/` and `tests/` untouched by me (git shows edits there; they are the other developer's).
