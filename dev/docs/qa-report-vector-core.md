# QA report: vector-core (EF-2, EF-3, EF-4)

## Кратко (RU)

- Вердикт: PASS, блокеров и major-дефектов нет. Полный прогон: 873 passed, 6 skipped; ruff, format, test_model_docs, test_layering зелёные.
- Сравнение с независимым scipy-эталоном в декартовой форме (DOP853): скорость схода с рельса, апогей, посадка совпадают;
  ошибка посадки 0.0003 с и до 0.045 м при 84-90 град. При 45 град. позиция посадки 0.136 м (заявлено "<= 0.045 м при любом
  угле" - неверно для 45 град.; причина - шаг RK4 через изломы тяги, у старой модели то же самое, сходится с шагом).
- Ветер через `air_velocity` (постоянный и по высоте), аэрофлюгер (тяга по v_rel разворачивается в ветер), рельс под ветром
  (действует только составляющая вдоль рельса) совпадают со scipy до 2e-3 м.
- Мутационная проверка: 25 мутаций; новые тесты EF-2..EF-4 убили 24, одна (захват рельсом на площадке при поперечной скорости)
  выжила, плюс шаг в бисекции не проверялся. Добавлен файл `tests/unit/simulations/test_point_flight_wind.py` (14 тестов), оба пробела закрыты.
- Мелкие замечания: `rail_length=inf` принимается (рельс бесконечный); `rail_exit_speed` для участника, не стартовавшего на рельсе, равен
  скорости в последней точке; новая модель в 1.5-2x медленнее старой по CPU.

## Verdict

PASS. No blocker or major defects. Three minor findings (M1-M3) and one observation. Full suite 873 passed, 6 skipped
(111 s); `ruff check`, `ruff format --check`, `tests/test_model_docs.py`, `tests/test_layering.py` all green.

## 1. Scipy reference, FX27 (Cartesian, DOP853 rtol 1e-12), dt = 0.01 s, rail azimuth 133 deg

Reference written from scratch (scratchpad `ref.py`): 1-DOF rail with the hold-down rule, free flight with thrust
along `unit(v_rel)`, drag `-K|v_rel| v_rel`, break points at thrust-curve knots. Library apogee is above sea level
(pad 160 m); the reference apogee is relative to the pad, so 160 m is subtracted.

| elev (deg) | exit speed err (m/s) | landing time err new (s) | landing pos err new (m) | landing pos err old (m) | landing time err old (s) | apogee err new (m) |
|---|---|---|---|---|---|---|
| 45 | -5.75e-4 | -0.00000 | 0.136 | 0.136 | -0.00000 | -0.008 |
| 84 | -5.08e-4 | 0.00033 | 0.045 | 0.045 | 0.00033 | 0.046 |
| 89 | -5.07e-4 | 0.00033 | 0.008 | 0.008 | 0.00033 | 0.048 |
| 89.998 | -5.07e-4 | 0.00033 | 0.000 | 0.804 | 0.01502 | 0.048 |
| 90 | -5.07e-4 | 0.00033 | 0.000 | 0.000 | 0.00033 | 0.048 |

- Reference: exit speed 58.835 (45), 58.251 (84), 58.240 (89), 58.2399 (89.998, 90) m/s; apogee above pad 1704.09 (45),
  3388.44 (84), 3427.81 (89), 3428.95 (90) m; landing time 38.1978 / 54.2150 / 54.5442 / 54.5536 / 54.5536 s.
- Old vs new: exit speed differs by <= 1.2e-13 m/s, apogee by <= 1e-4 m.
- The -5e-4 m/s exit error and the landing errors are RK4 stepping over the thrust-curve knots and converge with the step
  (84 deg: exit err -5e-4 / -5e-5 / -2e-6 at dt 0.01 / 0.0025 / 0.001; landing pos 0.045 / 0.016 / 0.006 m;
  45 deg landing pos 0.136 / 0.069 / 0.023 m).
- **M1 (minor, documentation):** the claim "<= 0.045 m at every angle" fails at 45 deg (0.136 m, a 5.2 km range); the old model
  gives the same 0.136 m, so it is not a regression. The 89.998 deg fix is confirmed (0.015 s / 0.80 m -> 0.0003 s / 0.000 m).
- 90 deg: x = y = 0 exactly; all finite, also under `np.errstate(all="raise")`.
- CPU time, 140 s flight at 0.01 s (machine busy with other agents, so noisy): old 3.0-4.5 s, new 4.6-7.3 s (1.5-2.1x).
  Not a defect; noted as the notes already say.

## 2. Force directions, signs, NaN safety

- Drag opposes `v_rel` in ascent and descent (drag-sign mutation killed; vertical descent closed form passes).
- Thrust while descending (new test): falling at 50 m/s with 500 N, axis points down along `v_rel`, acceleration
  `(T - K v^2)/m + g` to 1e-3 rel.
- `v_rel = 0` (pad, exact vertical apogee): no NaN, no warnings (`np.errstate(all="raise")`, 40 s vertical flight).
- Scenario with wind at the pad (rest, 20 m/s wind): finite, exit speed 58.248 m/s.

## 3. `air_velocity` seam against scipy

Constant wind (2, 8, 0) and height-varying wind (3 h/1000, 6 tanh(h/500), 0) m/s, rails 60/20, 84/250, 90/0 deg
(the first two have a wind component along the rail). Smooth thrust and mass so only RK4 error remains; state at 12 s
agrees to <= 2e-3 m / m/s and exit speed to 1e-6 rel. Probe on the FX27 case (landing, 0.01 s): landing time error
0.0002-0.0003 s, position 0.03-0.15 m (60 deg: 0.15 m, same stepping effect as in section 1), drift from the windless
landing 230-1050 m.

- Weathercocking: with an East wind and a vertical rail the rocket is pushed West during the burn (-16.5 m at 3 s vs
  +48.8 m windless on the 84/133 rail); the axis azimuth equals the azimuth of `v_rel` (-139.5 deg vs -139.5 deg) and the
  axis elevation equals `asin(-v_rel_z/|v_rel|)`. Thrust follows `v_rel`, so it turns into the wind while thrusting.
- Rail under wind: wind across the rail leaves the exit speed unchanged without drag (new test); a wind with an
  along-rail part matches scipy (60/20 case). On the rail the axis is the rail direction regardless of wind (mutation
  "rail axis follows v_rel" killed).

## 4. Rail

Verified (existing + new tests, probes): hold-down at zero/low thrust and while the vehicle burns propellant; slide-back
clamped at the pad; permanent release; airborne start not captured; start at the pad with a velocity across the rail is
free (gap closed, see section 7); start on the pad moving along the rail captured (exit 65.05 m/s from 5 m/s); start exactly
at the rail end or beyond it: free flight, identical to `rail_length=None`; `rail_length` 0, negative, NaN rejected
(`ConfigError`); `rail_length=1e-15` releases in the first step (exit 0.002 m/s); mixed ensembles (pad, airborne,
heavy never-leaving, moving on pad, different rail directions) are bitwise equal to the single runs.

- **M2 (minor):** `rail_length=inf` is accepted; the rocket then never leaves the rail (an infinite rail) and the run
  reports a rail exit speed equal to the last speed. Expected for an infinite rail, but unvalidated. Suggest rejecting
  non-finite values or documenting.
- **M3 (minor):** for a member that never started on the rail (airborne start, `rail_length` given),
  `rail_exit_speed` is the speed at the last sample (335.2 m/s in the probe), not NaN or absent. The notes say a member that
  "never left" reports its last speed, which is meaningless for an airborne member and pollutes the ensemble `max`.

## 5. Step index

Constant across the four RK4 stages, and also across all calls of the release bisection (new test: every call's `t`
lies in its step's span, indices non-decreasing, dozens of extra calls observed). A per-step random force table drawn from
a seeded generator gives bitwise-identical results for the same seed and different ones for another seed (new test).

## 6. Accessors, `to_dict`, old layouts, metrics

Hand values at t = 20 s (84/133): speed 50.489 = |v|, flight path angle 64.098 deg = asin(-vz/|v|), heading 133.0 deg
(= atan2(vE, vN)), altitude 160 - z, downrange hypot(x, y): all equal. Speed is the ground speed also with wind
(273.73 = |v|). `Trajectory.to_dict()` carries the frame (`{'earth': 'flat', ...}`) and is JSON-serialisable; old layouts
build and their tests pass. `metrics/flight.py`: `apogee` / `apogee_time` equal the run's metrics (3548.481 m, 24.54 s);
the post-hoc proxy `rail_exit_speed(trajectory, 12)` gives 58.50 vs the true 58.251 m/s (documented proxy, sample-accurate
only).

## 7. Mutation check

25 mutations applied in a scratch copy of the tree (scratchpad `mutate.py`), tests of EF-2..EF-4 plus my new file:
drag/weight/mass-flow sign, rest fallback, no fallback, hold-down variants (3), no slide-back clamp, release not
permanent, airborne capture, rail-length check, step index in bisection and in rail stepping, wind ignored (force and
axis log), azimuth swap, rail axis follows `v_rel`, no free remainder after release, coarse bisection tolerance, exit
speed lost, extra forces dropped, heading threshold, altitude sign, thrust axis reversed.

- 24 of 25 killed by the original tests plus mine. Two gaps found in the original tests and closed:
  - "airborne captured" (`starts_on_rail` returns `at_pad` only) survived: no test started on the pad with a velocity
    across the rail. Added `test_a_member_at_the_pad_moving_off_the_rail_is_not_captured`; mutation now killed.
  - "step off in bisection" was killed only by my `test_step_index_is_constant_inside_the_release_bisection_too`
    (the original step test ran without a rail).
- Wind seam had no test at all before; now covered by 6 parametrised scipy cases plus weathercocking and rail-wind tests.

## 8. Tests added

`tests/unit/simulations/test_point_flight_wind.py` (14 tests, about 20 s): wind vs scipy (6), wind across rail, weathercocking,
step index in bisection, seeded per-step random force, NaN safety at `v_rel = 0`, thrust while descending, pad off-rail
velocity not captured, mixed ensemble batch equals single.

## 9. Gates

`ruff check .` and `ruff format --check .` clean; `tests/test_model_docs.py` and `tests/test_layering.py` pass (67);
full `pytest`: 873 passed, 6 skipped, 111 s.
