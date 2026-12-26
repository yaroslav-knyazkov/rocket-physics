# QA report: planar-fast (commit 055c031, wt/planar-fast)

## Кратко (RU)

- Вердикт: принято. Быстрый planar RHS воспроизводит `Planar(reference=True)` с точностью около 1e-13 (порог 1e-9) во всех проверенных сценариях.
- Блокеров и major-дефектов нет. Один minor: в коммит попали мусорные файлы `p.out` и `x.npy` в корне репозитория (удалить перед слиянием).
- Добавлены 22 теста QA на граничные случаи: нормаль плоскости не по азимуту рельсы (8 азимутов), тангаж по всему кругу и знак кватерниона, нулевая скорость, масса на границе выгорания (оба варианта инерции: `propellant_inertia` и `grain`), смешанный ансамбль с куполами, устаревший кэш, ненормированные кватернионы, старт из `reduce()` с `t0 != 0` и выгоранием внутри полёта, актуатор (сила и момент), цикл avionics/EKF с consumer и актуатором, sensor_log, Monte Carlo.
- Полный прогон: 1793 passed, 14 skipped, 25 deselected (perf/crosscheck/validation), включая `test_model_docs.py`. Перф-тест (>=3x) прошёл. `ruff check .` и `ruff format --check .` чисты.
- Что делать: убрать `p.out`/`x.npy`; новые тесты оставить в `tests/`.

## Verdict

ACCEPTED. No blocker or major defects. One minor defect (stray files committed).

## Acceptance criteria

| # | Criterion | Result |
|---|---|---|
| 1 | Fast == reference to <= 1e-9 on state history, same time grid and events: headwind, crosswind, canopy descent, unstable rocket (developer's tests, re-run green); mid-flight `reduce()` -> `PlanarStart`, `stop_at="apogee"`, `t0 = 2.1`; actuators; ensembles; avionics/EKF loop; sensor_log | PASS (my tests below) |
| 2 | Fallback to the reference when the plane lock does not hold gives identical results | PASS (developer's `assert_array_equal` tests; my wrap/sign sweep never triggers a spurious fallback difference) |
| 3 | Step guards and the tail-first warning fire with the same messages | PASS (`test_the_step_limits_are_the_references_with_the_same_message`; tail-first warning still emitted in `test_flight_planar.py` under the default fast path, full suite green) |
| 4 | Point-mass goldens bit-identical | PASS (golden tests are in the full suite, green; point-mass path untouched) |
| 5 | >= 3x per step | PASS (`pytest -m perf`, 1 passed; developer measured 3.6x per step, 4.4x on the full demo) |

## Test areas

### 1. Derivative level: `tests/unit/dynamics/test_planar_fast_edges.py` (16 tests, all pass)

Fast vs `Planar(reference=True)` derivatives, N=1 (Python-float path) and N>1 (numpy path):

- Plane normals for 8 azimuths (0, 33, 90, 135, 180, 217, 270, 359 deg): none of them is "the rail azimuth" of the rocket, so the `a`/`b` basis of `PlaneFrame` is exercised for every quadrant.
- Pitch over the whole circle (13 points from -pi to pi, pi -+ 1e-9, 3.5, -4.0 rad: theta wrap), both quaternion signs (q and -q). No discrepancy.
- Zero airspeed (at rest; ground wind exactly cancelling a non-zero velocity): finite, equal to reference.
- Mass at and around the burnout boundary (5.0, 5.0 - 1e-9, 5.0 + 1e-12, 5.25, 5.5, 5.5 + 1e-12, 5.6, 4.0) for both inertia inputs (`propellant_inertia` and `grain`), N=1 and N=2.
- `pitch_properties` vs `at`: `assert_array_equal` (bit-identical) for both inertia inputs, over 71 masses plus boundary values, scalar, 1-D and 2-D mass.
- Canopy ensembles: mixed open/closed, all open, none open, area 1e-9, and N=1 with open/closed canopy.
- StepCache: other time with the same state (miss), other `sources` with the same t and y (miss), single use (second read recomputes), velocity-only change (miss), in-place mutation of the checked array (miss). No stale value served.
- Unnormalised quaternion, scale 1e-3, 0.5, 3, 1e3: equal to reference.

Note on the metric: the North acceleration of an East flight is zero up to round-off (about 1e-15 vs 1e-15), so each column is compared against max(column max, 1e-9 x largest column). Observed agreement is about 1e-13 elsewhere.

### 2. Whole flights: `tests/unit/simulations/test_planar_fast_edge_flights.py` (7 tests, all pass)

Reference and fast flights are made by switching `Planar.__init__`'s default `reference` flag.

- Mid-flight start from `reduce()` for all three methods (`air-relative`, `ground-velocity`, `launch-plane`): the plane is 10 deg off the rail azimuth, the state has sideslip and yaw rate, a wind, `t0 = 2.1`, burnout at 2.5 s inside the run, `stop_at="apogee"`. State history <= 1e-9, same `t` grid, same events (burnout event present), same metrics.
- Same with an actuator that returns a force and a moment.
- Ensemble of 3 members (different pitch, speed, mass, height) with a canopy opening 0.3 s after each member's own apogee: the members open at different times (asserted), so mixed canopy/rigid steps occur. Equal to reference.
- Avionics/EKF loop (`run_flight_from_scenario(consumer=, actuator=)`, noisy sensors, planar truth, moment-making actuator): trajectory, events, consumer calls, command times, sensor_log series (truth 1e-8, measured 1e-6) and the `rejected`/`skipped` counts all agree.
- Monte Carlo (3 samples, dry mass and rail elevation dispersed, oblique wind): all metrics equal to 1e-8.

Cache check (instrumented run of 401 steps): `evaluate_shared` is called 1476 times, about 4 per free step (one for the check, three for stages 2-4), so stage 1 does hit the cache in a real flight.

### 3. Runs

- `ruff check .` and `ruff format --check .`: clean (341 files).
- Full suite (`pytest`, default addopts): 1793 passed, 14 skipped, 25 deselected, 3 warnings (the existing tail-first warnings), 17 min under load from other projects' pytest runs. Includes `tests/test_model_docs.py` and `tests/test_layering.py`.
- `pytest -m perf` on `test_planar_fast_flight.py`: 1 passed.
- `mypy`: not run (advisory, outside the gate).

## Defects

| ID | Severity | Description | Steps | Expected / actual |
|---|---|---|---|---|
| PF-1 | minor | Two stray binary files committed in the repo root: `p.out` (69 KB) and `x.npy` (144 KB) | `git show 055c031 --stat` | Expected: only source, tests and notes. Actual: `p.out` and `x.npy` are part of the commit. Remove them before merging. |

## Observations (not defects)

- A state outside the plane family falls back to the reference RHS at every call, so a start with a quaternion more than 1e-12 off the family (or a velocity with more than 1e-9 m/s across the plane) costs speed, never accuracy; the first `after_step` projects it. Verified by the developer's fallback tests and my mid-flight `reduce()` runs.
- `StepCache` keys on `sources` identity, time and the first 7 columns. When `march` calls `check_step` on `current[flying]` and the RHS gets a different subset (some members on the rail or landed) the cache simply misses: correct, only slower.
- The perf ratio in my run was taken on a machine loaded by other pytest runs; the ratio test still passed.

## Files added by QA

- `tests/unit/dynamics/test_planar_fast_edges.py`
- `tests/unit/simulations/test_planar_fast_edge_flights.py`
- `tests/planar_edge_helpers.py`
