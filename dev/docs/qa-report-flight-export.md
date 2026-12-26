# QA report: flight-export (presentation layer)

## Кратко (RU)

- Вердикт после второго раунда: **принимается**. D1, D3, D4, D5, D6 исправлены и проверены своими пробами; регрессий не найдено.
- Открыт только D2 (major, скрытый; передан сессии 3DOF): новое состояние перед `vel`/`pos` даёт молча неверные Mach, q, сопротивление и ускорение. До появления таких раскладок не проявляется.
- Изменение поведения: `write_sample_csvs` теперь отказывается писать поверх существующего файла.
- Остатки, не блокирующие: в сводке одного полёта «Time of apogee» по-прежнему берётся по отсчёту (и без апогея показывает конец расчёта); в прогоне без апогея `apogee_agl` равен высоте в конце и входит в гистограмму.
- Вне этой ветки замечено: если кривая тяги не кончается нулём, тяга действует и после `burn_time`.
- Тесты: 200 целевых прошли, затем добавлен один тест (файл QA: 11 прошли); ruff чист. Полный прогон и mypy не запускались.
- Разделы о дефектах ниже описывают состояние первого раунда; статусы — в разделе Round 2.

## Scope and method

Branch diff `origin/main...HEAD`: `src/rocket_physics/presentation/`, the `apogee_time` metric in
`simulations/monte_carlo.py`, their tests. Values were recomputed in separate probe scripts (own
ISA troposphere, force balance, normal equations, Mahalanobis distance), not through the code's
helpers. Production code was not changed.

## Test results

| Run | Result |
|---|---|
| `test_presentation_{csv,plots,sensitivity,info}.py`, `test_layering.py`, `test_model_docs.py`, `simulations/test_monte_carlo.py` | 177 passed (152 s) |
| `tests/unit/test_qa_flight_export.py` (new) | 10 passed |
| ruff check / format, `presentation/` and the new test file | clean |

The full suite was not rerun (developer's result: 1434 passed, 6 skipped). mypy was not run.

Tool note: the worktree write guard blocked one QA shell command (an unneeded `rm` in the session
scratchpad before a probe). The cleanup was dropped, not reworded; only the probe was run. Message:
`PreToolUse:Bash hook error: [bash "${CLAUDE_PROJECT_DIR}/.claude/hooks/block-bash-write.sh"]: Blocked: this Bash command performs a file write, but its target could not be resolved (a variable, a substitution, or a quoted path), and task worktree 'c:/users/knyazkovs/desktop/yaro/rocket-physics-worktrees/flight-export' is active — so it may land in the MAIN repo, bypassing block-main-repo-write.sh. Use the Write/Edit tool instead, or repeat the command with an absolute path inside c:/users/knyazkovs/desktop/yaro/rocket-physics-worktrees/flight-export.`

## Defects

Failing checks for these are described here and are not in the test file.

### D1 (major): thrust is wrong for a pressure-corrected motor

- Where: `simulations/flight_history.py:88` (`thrust=models.thrust(t)`), exported by
  `presentation/csv_export.py` and drawn by the thrust/drag panels. The file is not in this diff,
  but the export is what exposes the number. It is outside the four directories that are off
  limits.
- Steps: `tests/data/demo_rocket.toml` with ISA, `motor.reference_pressure = 101325`,
  `motor.nozzle_exit_area = 0.002`, `site.elevation = 1400`; `write_flight_csv`; compare
  `thrust [N]` with `m dV/dt + body_drag + m g sin(gamma)`.
- Expected: the thrust the flight used, `models.thrust_at_altitude(t, altitude)`.
- Actual: the raw curve.

| t [s] | CSV thrust [N] | thrust from the dynamics [N] |
|---|---|---|
| 0.71 | 150.0 | 181.55 |
| 1.26 | 134.4 | 166.19 |
| 1.76 | 57.6 | 89.72 |

Without `reference_pressure` the two agree to 0.001 N.

### D2 (major, latent): a new state before `mass`, `vel` or `pos`

- Where: `simulations/flight_history.py:67,89` reads fixed columns 0:3, 3:6, 6;
  `presentation/csv_export.py:172` merges that history. Fixing `flight_history.py` was declared
  out of scope for this task.
- Not reachable today: only the point layout flies. It will be with the existing `6dof` layout
  `(pos, vel, quat, omega, mass)`.
- Steps: take a real point-mass result, rebuild `y` and the layout with a 4-wide `quat`
  (`q = [1, 0.25, 0, 0]`), call `flight_columns` / the plots.
- Expected: state columns plus derived columns equal to the 7-state result.
- Actual, at t = 1 s:

| Layout | What the CSV and plots show |
|---|---|
| `pos, vel, mass, quat` | all correct |
| `pos, vel, quat, mass` | `mass [kg]` correct; extra column `mass_2 [kg] = 1.0` (it is `q_0`); the states dashboard draws `mass` and `mass_2` in one "mass" panel. Drag and Mach correct |
| `pos, quat, vel, mass` | `speed` 1.03 (true 15.81), `mach` 0.0030 (0.0465), `dynamic_pressure` 0.64 (151.47), `body_drag` 0.0039 (0.909), `acceleration` 0 (18.66), `mass_2` 0 |
| `quat, pos, vel, mass` | the above and `altitude_agl` 0 (true 7.01), `altitude_msl` 100 (107.01), `mass_2` -7.01 |

`v_N/v_E/v_D`, `x_*` and `mass [kg]` stay correct in every case, so the file contradicts itself
without any error. The existing new-state tests use a raw result with no scenario, so they never
reach this path. Suggested fix: read `flight_history` through `layout.slices`, or refuse a
non-point layout there until it does.

### D3 (minor): cleanup in `write_sample_csvs` deletes files that existed before the call

- Where: `presentation/csv_export.py:120-121`.
- Steps: `write_sample_csvs(config, study, d, [0, 1])`; then call it again into `d` with a config
  or study that matches sample 0 and not sample 1.
- Expected: `ConfigError`, and the earlier good export intact.
- Actual: `ConfigError`, and `d/sample_0.csv` (from the first call) is gone, after being
  overwritten. Only `sample_1.csv` remains.
- Suggested fix: fly and check every sample before writing, or write to temporary files and
  rename at the end.

### D4 (minor): a repeated index turns the mismatch error into `FileNotFoundError`

- Where: `presentation/csv_export.py:120-121`.
- Steps: as D3 with `indices=[0, 0, 1]`.
- Expected: `ConfigError`. Actual: `FileNotFoundError ... sample_0.csv` (the same path is unlinked
  twice). Fix together with D3.

### D5 (minor, needs a decision): `apogee_time` is the highest stored sample, not the apogee event

- Where: `metrics/flight.py:18-21` via `simulations/flight.py:182`, reported by
  `simulations/monte_carlo.py:203`.
- Largest difference from the event over 8 rail elevations: about half a step.

| `max_step` [s] | max difference [s] |
|---|---|
| 0.01 | 0.0050 |
| 0.05 | 0.0249 |
| 0.1 | 0.0476 |
| 0.25 | 0.109 |

- A second effect: a run that ends before apogee (`duration = 2`) reports `apogee_time = 2.0` and
  the height there as `apogee_agl`. The study CSV marks such a row `not_landed` and nothing says
  there was no apogee; histograms and sensitivity include it.
- Recommendation: use the event time in the Monte Carlo metric, and `nan` when there is no apogee
  event. `apogee_agl` has the same sampling, but its error is second order (below 1 mm at
  0.01 s) and can stay.

### D6 (minor, needs a decision): LAE is biased low with few samples

- Where: `presentation/sensitivity.py:85`, `np.var(residual, ddof=1)`, divides by `N - 1`. The
  residuals of a fit with `p` inputs have `N - p - 1` degrees of freedom.
- `N = 5, p = 3`: LAE 4.6 % (with `N - p - 1`: 16.3 %). `N = 8, p = 3`, 4000 trials with a true
  unexplained share of 25 %: mean LAE 15.8 % against 23.3 %.
- At `N = 500` the difference is 0.01 points. The docstring says both "sample ones (N - 1)" and
  that LAE "comes out low" with few samples, so this is a stated choice.
- Recommendation: use `N - p - 1`. What RocketPy does here was not checked (not installed).

## Verified, no defect

- CSV against own calculation (elevation 1400 m, azimuth 30, elevation angle 80): `altitude_agl`
  and `altitude_msl` to 1e-13 m; Mach, q and `drag = q S Cd` to 1e-15 against ISA at geometric
  altitude; NED signs, track bearing 30 degrees; axis angles are in radians as labelled.
- Sensitivity: effects equal an independent least squares (independent and correlated inputs,
  `N = p + 2`); shares follow the criterion's formula; `share.sum() + lae = 100`; failed samples
  with finite values are dropped; a single sample gives a clear `ConfigError`; `scale_normal`
  factors are handled.
- 95 % ellipse: the drawn outline has Mahalanobis distance squared 5.991 at bearings 0, 30, 90,
  135, 170; it holds 94.8-95.3 % of 4000 Gaussian points.
- Flights that do not land, end before apogee, end on the rail, have no parachute or NaN Mach:
  all 13 flight plots and the CSV are produced without errors or warnings, into a path with spaces
  and non-ASCII characters. No `pyplot` figure is registered.
- Studies with all samples failed, one sample, none landed: plots and CSV work;
  `write_sample_csvs` returns `[]` for all failed.
- A failure reason with commas, quotes and line breaks stays one CSV field.
- Monte Carlo CSV rows agree with the re-flown samples (initial mass, thrust factor, rail
  elevation, landing point).
- Wrong-config detection catches changed parachute delay, area and `max_step`. It does not flag a
  changed latitude or a longer `duration`, which do not alter these flights.
- Layering test passes; nothing outside `presentation/` imports it; nothing changed in
  `dynamics/`, `estimation/`, `sensors/`, `actuators/`.

## Observations (not defects)

- Correlated inputs: shares plus LAE still sum to 100, but LAE then does not measure the
  unexplained variance (opposite-sign case: LAE 11 %, real unexplained 58 %). Inputs are drawn
  independently and the docstring states the assumption. A duplicated input splits its effect in
  half; the engine cannot produce one.
- A raw result without `config_echo` has no derived columns, so `plot_altitude` raises a clear
  `ConfigError` although `x_D` is present.
- `write_flight_csv` does not create missing folders; `save_figure` does.
- `control_command` has no unit (it depends on the control law), and dispersed inputs that are not
  in `INPUT_UNITS` get a header without a unit.

## Round 2 (QA-verified, commits `faaa39f` and `b9fd188`)

Verdict: **accepted**. Only D2 stays open, outside this task.

| Defect | Status | Evidence from QA's own probe |
|---|---|---|
| D1 | Fixed, verified | Thrust recorded inside the flight equals the CSV value at every matched sample (1271 and 785 samples, difference 0), including burn times 1.7 s and 2.0 s. It agrees with the force balance during the burn and after it. At the burnout sample both use the curve value without correction. CSV, `FlightInfo` and the plot line are equal. Without `reference_pressure` the values are the curve, as before. |
| D2 | Open (3DOF session) | `flight_history.py:67,93` still read fixed columns. |
| D3 | Fixed, verified | Existing target, mismatch part-way, `RuntimeError` and `KeyboardInterrupt` mid-write, a directory in the target's place, a file as the output directory: nothing that existed before was changed or deleted, and no partial file stayed. |
| D4 | Fixed, verified | Repeated indices are written once; with a mismatch the error is `ConfigError`; a generator of indices works. |
| D5 | Fixed for Monte Carlo, verified | `apogee_time` equals the event exactly; NaN before apogee and for a rocket that stays on the pad. Study CSV, statistics, `MonteCarloInfo`, dashboard and re-fly work with all NaN, without warnings. |
| D6 | Fixed, verified | LAE equals an independent `N - p - 1` computation, with a constant input not counted; shares plus LAE give 100. Mean LAE at `N = 8, p = 3` is 23.3 % (was 15.8 %). |

No regressions found.

Round 2 tests: 200 passed (presentation, QA, `test_flight_history.py`, `test_monte_carlo.py`,
layering, model docs; 161 s). After that QA added one test (interrupted re-fly), and the QA file
passed with 11. ruff check and format are clean on the repository. The developer's full run is
1453 passed, 6 skipped; it was not repeated. The developer changed the residual degrees of freedom
in the QA sensitivity test to match D6, which is correct.

Remaining notes, none blocking:

- The single-flight summary (`presentation/layout.py:240`) still shows the highest stored sample as
  "Time of apogee", so it can differ from the study by up to half a step, and shows the end time for
  a run without apogee.
- A run without apogee still has a finite `apogee_agl` (height at the end), which enters the apogee
  histogram and sensitivity.
- `write_sample_csvs` now needs a directory without the target files; a second identical call is
  refused. This is documented in its docstring. A failed call can leave an empty new directory.
- Total, average and specific impulse stay thrust-curve values; their labels say so.
- Outside this branch: a thrust curve whose last value is not zero keeps that thrust after
  `burn_time` in the flight itself (100 -> 150 -> 40 N curve, `burn_time = 1.7`: 40 N at 2.0 s,
  confirmed by the force balance), while the propellant flow stops. The export reports it
  faithfully. Worth a separate ticket.
