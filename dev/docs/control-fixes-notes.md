# Control fixes: QA findings and LaTeX links (branch wt/control)

Format: defect -> fix -> test. New tests: `tests/unit/simulations/test_control_fixes.py` (17) and the two former
xfails in `test_qa_control.py` (now plain tests). Full suite: 1332 passed, 6 skipped. ruff, ruff format clean; mypy only
`barrowman.py:96`. `demo_flight.py`, `demo_kalman.py`, `demo_reaction_wheel.py` run.

## Part 1: defects

| ID | Fix | Test |
|---|---|---|
| D1 | `Actuator.reset()` added to the protocol (required). `AirbrakeActuator.reset` -> `HeldCommand.reset` (clock 0, closed); `ReactionWheels.reset` clears the motor command. `FlightControl.__init__` and `run_rotation` call it at the start of a flight. | `test_a_reused_airbrake_actuator_flies_the_same_flight_again` (bitwise), `test_reset_closes_the_airbrake...`, `test_reaction_wheels_used_again...` (wheels had the same fault: the old motor command survived), `test_qa_control` D1 |
| D4 | `FlightControl.before_step` refuses a step whose time is not after the last logged row: `ConfigError` "a FlightControl serves one flight". | `test_a_flight_control_used_for_a_second_flight_is_refused` |
| D2 | The loop ends at "estimated speed <= 0" only after it has seen a speed > 0 (`_climbing`). A controller start at t = 0 now controls. | `test_qa_control` D2 |
| D3 | `gains.start_time` must be finite and >= 0 (`ControlSpec`), `Scheduler` refuses a task with `start_time < 0` or NaN. | 3 tests |
| M1 | `march` no longer sets the exit speed of a member still on the rail at the end; the metric `rail_exit_speed` is absent for a rocket that never left. (Old test `...never_leaves_the_pad...` now asserts absence.) | `test_the_rail_exit_speed_is_absent...` |
| M2 | `histories` matches log rows to samples by step index (the march calls `before_step` once per step), not by time. | `test_the_log_at_the_burnout_sample...` |
| F2 | `MIN_HEIGHT_STD = 0.1` m floor on the barometer height sigma (`max`, so noisy cases do not change). | `test_the_height_spread_has_a_floor...` |
| M3 | A controller that returns `None` -> `ConfigError` "returned None". | test |
| M4 | `FlightControl.force` checks the shape of the actuator force against `pos` -> `ModelError` naming the shape. | test |
| M5, M6 | Docstrings: `FlightControl` example has `assumed_elevation`; `run_rotation` says `inertia` is `body_inertia(cad)`. | - |
| M7 | `ConfigModel.refuses_unknown_keys` (class flag, off by default) set on `SensorSpec`, `ControlSpec`, `Airbrake`, `AirbrakeDragSelection`: message names the keys and lists the allowed ones. `gains` keys are checked per law (`<required gain>`, `start_time`). The four brake drag config models are `extra="forbid"`, and `_model_config` appends "allowed parameters" for such errors. Open-loop `gains` stay free (existing tests use `kp`). | 5 tests |
| Readability 1 | `SAME_INSTANT_S` renamed: `SAME_TASK_TIME_S` (tasks, 1e-9, equals grid `SAME_POINT_S`) and `SAME_EVENT_TIME_S` (march, 1e-11). | - |
| Readability 2 | `FlightControl.force` keeps the float `==` (the stage-1 test needs it) and says in a docstring why it is exact. M2 no longer depends on it. | - |
| Readability 4, 5, 6 | One-line comments (accelerometer fed the truth, `_now`, FlightControl by hand vs scenario). | - |
| N1-N4, F3 | Docstrings: N1 in `scenario_control.py` and `control_loop.py`; N2 in `reaction_wheel.py` (and LaTeX actuation.tex); N3 in `run_rotation`; N4 in `config/control.py`; F3 in `target_apogee.py` and loop.tex. | - |
| F1 | Filter unchanged. Limit with QA's numbers in `_Estimator`, `estimation/vertical.py`, `scenario_control.py`, and estimation.tex (one paragraph). | - |

Test helper actuators in `test_control_flight.py`, `test_point_mass_force.py`, `test_rotation.py` got a `reset` method (the protocol now needs it).

## Part 2: LaTeX links

`Implements:` lines added: sensors (reading, specific-force, baro-height, baro-error), estimation (predict, update, vertical-model),
control (coast-gain, coast-time, drag-needed), actuation (rate-limit, wheel-body, wheel-torque, allocation), actuators (brake-force,
wheel-moment), aero (airbrake-models), montecarlo (std-error, ellipse). `\notsim{coded, but not cited}` removed for all of them
(actuation.tex, estimation.tex, loop.tex, aerodynamics.tex, forces.tex, montecarlo.tex). `eq:control:plan` stays marked "not coded".
Extra: label `eq:thrust:pressure-correction` added in thrust.tex with an `Implements:` in `pressure_corrected.py` (the old "no label" note was stale).
Stale `Docs:` lines repointed: kalman, vertical, control_loop, target_apogee, pressure_height, airbrake actuator, `pressure_corrected.py`,
`from_curve.py`, `models/README.md`.

LaTeX text changed because of the fixes or QA: estimation.tex (floor on sigma_h, F1 paragraph, loop ends only after a climb), loop.tex
(delay claim now carries QA's numbers: 1850 m target 2.2 / 15.9 / 9.7 m, 1975 m: 0.02 m; slow brake 7.8 m; the removed `\restodo` for the
tighter run), actuation.tex (soft speed limit). The same "delay matters little" sentence in `flight-control-notes.md` corrected.

## Not fixed, and why

- F1: by instruction, design decision is the user's (attitude input to the filter).
- F3: accepted limit, documented.
- `moment=None` of a user actuator is still accepted silently (point mass ignores the moment).
- A NaN command from a controller still ends as `StepFailure: non-finite state` (not on the list).
- The LaTeX was not compiled here (no TeX run); edits are removals of `\notsim` lines and plain paragraphs.
- Behaviour changes the user will notice: `Actuator` needs `reset()`; `start_time = 0` works; negative start time and unknown keys are refused;
  a rocket held on the rail has no `rail_exit_speed`; barometer sigma floor 0.1 m; the log row at the burnout sample is now right.
