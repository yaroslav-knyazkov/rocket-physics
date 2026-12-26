# QA report, batch 3 (wt/dof-ekf: DE-S2, DE-R1, DE-R2, DE-E4, DE-E5, DE-D1)

## Кратко (RU)

- Вердикт: **принято**, блокеров и мажорных дефектов нет. Полный прогон: 1743 passed, 14 skipped, 24 deselected; ruff check/format чистые;
  тесты графиков (matplotlib-интерпретатор): 60 passed. B2-D1 (CSV) и B2-D2 (planar с огромным C_mq) исправлены, проверено руками.
- Дефекты: 1 minor (ложное предупреждение «tail-first» от отсчёта в t=0 на направляющей: alpha = pi/2 + 1 ulp при ветре и нулевой скорости),
  1 minor по тексту примера (demo_planar объясняет разницу только «флюгерованием»).
- (a) +55 м planar против точечной массы: не баг. Без ветра +1.5 м (0.07 %), на вертикальной направляющей без ветра совпадение до 0.01 м
  (значит, осевая сила, тяга, масса, площадь, jet damping одинаковы). Разница целиком от ветра: точечная масса мгновенно ставит ось по
  скорости относительно воздуха (идеальное флюгерование) и переоценивает потерю высоты, плюс planar отбрасывает поперечный ветер.
- (b) Предупреждение в demo_6dof ложное: ракета очень устойчива (запас 5.6 калибра), alpha_total максимум = 90.00000000000001 град в t=0 на рельсе.
- (c) Производительность: ~13 мс на шаг planar (точечная масса ~2.5 мс), 4 вызова RHS на шаг ~3.3 мс. Горячие точки: нормальная сила
  (C_Na(Mach) через scipy.quad на каждый вызов) ~31 %, np.cross ~16 %, check_step ~11 %, масса/инерция ~8 %, атмосфера ~5 %.
  Реально ускорить в 2-3 раза кэшированием/векторизацией без смены физики; 5-10 раз потребует специализированного planar-RHS.
- R3 точен (500 случайных состояний: ошибка 1e-14), старт с середины, goldens (файлы не менялись, тесты зелёные), документация ключей конфигурации: ок.

## Verdict

ACCEPT. 0 blocker, 0 major, 2 minor (B3-D1, B3-D2), 3 observations. B2-D1 and B2-D2 verified fixed.

## 1. Test runs

| Run | Command (summary) | Result |
|---|---|---|
| Full suite, default markers | `stage4-aero` venv python `-m pytest`, `PYTHONPATH=.../dof-ekf/src` (`rocket_physics.__file__` confirmed inside dof-ekf), no other pytest running | **1743 passed, 14 skipped, 24 deselected, 4 warnings, 1784 s** |
| Plots | `tests/unit/test_presentation_plots.py` with simulation-3 venv (matplotlib) | **60 passed** (49 s) |
| Lint | `ruff check .`, `ruff format --check .` | clean, 334 files formatted |

The 4 warnings are the tail-first warning (see B3-D1) in `test_flight_planar.py` (3 tests) and one more.
`validation`/`crosscheck`/`perf` markers (24 deselected) were not run: the EKF study is ~3.5 min on 4 workers and the reduction study
was not re-run (its conclusions were read, not reproduced).

## 2. Previous defects

| ID | State | Evidence |
|---|---|---|
| B2-D1 (CSV export broken for every flight) | **fixed** | `write_flight_csv` on 3 s flights of point, planar, 6dof: 302 lines each, no error; presentation tests green |
| B2-D2 (planar, huge `C_mq`, raw ValueError) | **fixed** | `ModelError: the time step 0.01 s is too long for the aerodynamic damping: ... Set integration.max_step to at most 0.0069 s.` |

## 3. Investigation (a): planar apogee 2023 m vs point mass 1968 m (`examples/demo_planar.py`)

The scenario HAS wind: a `profile` wind from 270 deg (the rail azimuth) growing 3 to 12 m/s with height and veering to 300 deg.
Apogee above the pad (30 s runs of `examples/demo_6dof.toml`, only the changed key listed):

| Case | point | planar | difference |
|---|---|---|---|
| demo as is (profile wind), 120 s | 1968.5 | 2023.0 (6dof 2022.9) | +54.5 |
| wind zero | 2063.54 | 2065.05 | **+1.5 (0.07 %)** |
| wind zero, rail 90 deg (vertical) | 2084.24 | 2084.24 | **0.00** |
| uniform 8 m/s from 270 (in the plane, headwind to the rail) | 1759.2 | 1948.5 | +189 |
| uniform 8 m/s from 0 (pure crosswind, outside the plane) | 1858.1 | 2065.05 (= no wind) | +207 |

Findings:

1. The vertical rail with no wind gives equality to 0.01 m: thrust, mass flow, axial coefficient vs `CD`, reference area, jet damping, rail
   exit and burnout handling are all identical between the models. No coefficient mismatch (CA vs CD) exists. The +1.5 m at 85 deg is the
   rocket axis lagging the gravity-turning velocity (small alpha, normal force), physical.
2. With wind the two models legitimately differ, for two reasons:
   - Planar discards the wind component across its plane (documented, by design; the pure crosswind case equals the no-wind planar flight).
   - The point mass is an ideal weathercock: its axis (and so its thrust) equals the air-relative velocity direction at once. At rail exit
     (about 25 m/s) 8 m/s of wind tilts the thrust by roughly 17 deg instantly, and the 1.1 kN thrust then pushes the rocket downwind-first,
     losing 300 m of apogee. A rigid body needs time to turn (omega_n of 1.5-3 rad/s at that speed), by when it has the speed to make the
     angle small. Inertia sweep (planar, uniform 8 m/s from 270): pitch inertia 4.0 kg m^2 -> 1948.5 m, 1.0 -> 1904.4 m, point mass
     (infinitely responsive) 1759.2 m: monotone toward the point mass. The pitch guard stopped a lower inertia from being flown at the
     demo's steps, so the limit itself was not reached; the trend, not the endpoint, is the evidence.
3. Conclusion: not a defect; the point mass overstates the wind loss (known cost of the "axial forces only" decision). The only
   problem is text: the demo prints "(the difference is the weathercocking, angle of attack)", which omits the dropped crosswind (B3-D2).

## 4. Investigation (b): "flew tail-first (alpha > 90)" in `examples/demo_6dof.py`

Reproduced with the 6 s crosswind flight (6 m/s from 0 deg). The cause is a false positive:

- `alpha_total` over the flight: 90.00000000000001 deg at t = 0 (speed 0, on the rail, v_rel = minus the 6 m/s horizontal wind, axis 85 deg
  elevation), then 19 deg at 0.15 s, 0.2 deg at 0.6 s, below 3 deg afterwards; static margin 5.6 calibers (very stable), apogee 1016.7 m.
- `_warn_about_the_body` (`simulations/flight.py:317`) tests `np.nanmax(alpha_total) > 0.5 * math.pi` over every stored sample including
  the rest sample on the rail, and the horizontal wind against a vertical-ish axis gives pi/2 plus one rounding step.
- Not a sign or frame bug: the angle is correct for a rocket at rest in a crosswind. Separately, a no-wind vertical flight run past
  apogee also warns, and there it is true (the rocket falls tail-first for the 1 s before the drogue opens): legitimate.

## 5. Investigation (c): performance of one planar flight

Measured without profiler, one member, `max_step` 0.01 s: planar 39 s for a 30 s flight (3000 steps), **13 ms per step**; point mass
same flight 7.4 s (2.5 ms). Each RK4 step calls the rigid RHS 4 times (about 3.3 ms per call, `total_loads` 3.6 ms of it under profile).
cProfile of 10 s of planar flight (1000 steps, 3908 RHS calls; times are inflated 1.7x by the profiler, shares are valid):

| Hotspot (cumulative) | share of run | Note |
|---|---|---|
| `loads._normal` -> `lifting.normal_slope` -> openrocket `normal_force` | 25 % (5.9 s) | `scipy.integrate.quad` (4886 calls, 1.7 s) and shape integrals recomputed at every RHS call, though C_Na and x_cp depend on Mach only |
| `numpy.cross` | 16 % (16.6k calls, 3.6 s) | tiny arrays; the Python wrapper dominates |
| `Dynamics.check_step` -> `pitch_frequency` | 11 % (2.6 s) | recomputes the normal slope every step |
| `air_around` + atmosphere `isa.state` | 11 % | repeated 5861 times (more than the RHS calls) |
| `mass.at` + `inertia_tensor` | 8 % | mass tables per call |
| `rigid_body_rates` + `quaternion_rate` | 11 % | |
| numpy overhead (`zeros`, `norm`, `moveaxis`, `full`) | ~15 % spread | arrays of shape (1, 3) |

Estimated speed-up (not implemented, estimates from the profile):
- Pre-tabulate C_Na(Mach), x_cp(Mach) once per flight (they are Mach-only): -25 %.
- Replace `np.cross`/`norm` by explicit arithmetic for one member, evaluate `check_step` every n steps or reuse the tabulated slope: -20 to -25 %.
- Cache atmosphere and mass properties per RHS call: -10 %.
Together about 2 to 3x. A dedicated planar RHS on scalars (3 positions-velocities, pitch angle, rate, mass; plain `math`, no (N, 3) arrays)
could plausibly reach 5 to 10x (point-mass speed is 2.5 ms/step, and the planar model has only about 1.5x the physics) but is a design
change. A larger step is blocked by the pitch guard (`omega_n dt < 0.3`, `omega_n` about 30 rad/s at 230 m/s on the demo rocket): a
semi-implicit/exponential treatment of the pitch mode would be needed; not tested. Controllers calling "fly to apogee" often should
also use `stop_at="apogee"` (DE-R1) so the descent is not integrated (a 30 s run above included 10 s of post-apogee flight).

## 6. Acceptance checks

| Item | Result |
|---|---|
| R3 exact in uniform wind | pass: 500 random 6DOF states and wind vectors through `reduce()`: `air_velocity_dropped` max 1.4e-14, `airspeed_planar - airspeed` max 5.7e-14; profile hint also 0.0. Unit tests `test_the_air_relative_plane_gives_the_3d_point_mass_apogee_in_a_uniform_wind` and `test_reducing_twice_is_reducing_once` pass |
| Mid-flight start | pass: `test_a_start_in_the_middle_reproduces_the_tail_of_the_full_run`, `test_a_6dof_state_mid_flight_reduces_to_a_planar_run_with_the_same_apogee`, `test_stopping_at_the_apogee_needs_a_climbing_start` pass |
| Avionics off, goldens bit-identical | pass: no golden/data file changed since 72d8f69 (`git diff --name-only`: only a new `tests/data/avionics_block.toml`); `Scenario.avionics` defaults to None; golden tests green in the full run |
| Config keys documented | pass: every `AvionicsSpec`/`EkfSpec` field in `config/avionics.py` is named in `de-e4-notes.md` / `de-e5-notes.md` (`liftoff_fraction`, `liftoff_sigmas`, `liftoff_threshold_g` now optional); sensor sub-keys are in the S1 notes |
| EKF consistency claims plausible | pass with caveats: NEES per dof 0.7-1.4 position/velocity, 0.4-0.7 attitude, NIS about 1, gate rejections single digits per thousands; consistent with each other and with the two reported fixes (relative liftoff, IMU angular acceleration of the point mass). Not reproduced here (validation marker). Caveats the study itself states: 6 flights per case instead of the spec's 100; diagonal NEES only; the study rocket (apogee 59 m, ignition at t = 0) is not the demo rocket, so the pad row is 3 samples |

## 7. Defects

### B3-D1 (minor): false "tail-first" warning from the rest sample on the rail
- Steps: `examples/demo_6dof.py` (or any 6DOF/planar flight with a horizontal wind and a near-vertical rail), 6 s.
- Expected: no warning (static margin 5.6 cal, alpha below 20 deg after 0.15 s).
- Actual: `UserWarning: the rocket flew tail-first (angle of attack over 90 degrees)...`; max `alpha_total` = 90.00000000000001 deg at t = 0, speed 0.
- Cause: `simulations/flight.py:317` takes the maximum over all samples including those on the rail at rest.
- Suggested fix for the developer: ignore on-rail samples (the function already has `on_rail`) or compare with a tolerance.
- Impact: the 3 warnings in `test_flight_planar.py` and the demo output are noise that hides the real warning.

### B3-D2 (minor, text): `demo_planar.py` explains the difference wrongly
- The printed line says the difference is "the weathercocking, angle of attack". Also responsible: planar drops the wind across the plane, and the
  point mass is an instant weathercock that overstates the loss (section 3). Suggest rewording and, optionally, a no-wind line.

## 8. Observations (no action required)

- `examples/demo_avionics.toml` and `tests/data/avionics_block.toml` still set `liftoff_threshold_g = 1.5` (valid override; DE-E5 notes mention it).
- The reduction/consistency studies use fewer flights than the spec; documented in their notes.
- The planar guard `omega_n dt < 0.3` blocks dt larger than 0.01 s and also stops low-inertia experiments (needed for a point-mass-limit study).
