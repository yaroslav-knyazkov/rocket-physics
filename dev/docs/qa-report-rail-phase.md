# QA report: rail-phase (point-mass launch-rail fix)

## Кратко (RU)

- Вердикт: PASS, блокеров и major-дефектов нет. Исправление рельсовой фазы работает: theta/psi строго равны
  значениям рельса до схода, скачка после схода нет, downrange больше не обрезается вдвое.
- Независимый эталон (мой scipy ODE по fx27-конфигу) совпал с библиотекой: сход 58.251 vs 58.251 м/с,
  Vmax 327.298 vs 327.293, апогей 3388.43 vs 3388.48 м, касание 54.215 vs 54.215 с, дальность 1128.64 vs 1128.68 м.
- Без `rail_length` результат побитово совпадает с origin/main (27 массивов, d=1,2,3, ансамбли).
- Найдено 4 minor-замечания: (1) с `rail_length` и воздушным/движущимся `y0` ракета "приколачивается" к площадке
  (V<=0 и сила<=0 -> заморозка), (2) `rail_length<=0` в прямом вызове воспроизводит исходный баг, (3) прогон
  "навсегда на площадке" 3.3 с, не ~1 с, (4) hold-down в RHS не ловился тестами (клемп после шага его маскирует);
  добавлен файл теста для этого пробела.
- Полный прогон: 394 passed (383 + 11 моих), ruff check/format чистые, test_model_docs и test_layering зелёные.

## Verdict

PASS. No blocker or major defects. 4 minor findings, one test-coverage gap (closed by a new test file).

## Environment / what was run

- Worktree `C:/Users/KNYAZKOVs/Desktop/yaro/rocket-physics-worktrees/rail-phase`, `.venv/Scripts/python`.
- Default full suite (`python -m pytest -q`): 383 passed before my test file, **394 passed** after (my file adds 11).
- `tests/test_model_docs.py` + `tests/test_layering.py`: 67 passed. `ruff check .`: clean. `ruff format --check .`: clean.
- Mypy not run (advisory per profile).

## Acceptance criteria

| # | Criterion | Result | Evidence |
|---|---|---|---|
| 1 | theta/psi exactly rail values until release, no jump after | PASS | fx27 run: theta=84.0 exactly while on rail; after release matches my ODE to 1e-4 deg at t=1, 3, 10 s (e.g. t=3: 83.0638 vs 83.0638). Mixed ensemble d=3 psi constant. |
| 2 | No backward slide / below pad; mass still burns; RK4 stages | PASS (see M-4) | const-thrust tests; zero-thrust held at el=0 and 84 deg: V=0, h=h0, x=0. Burst-then-slide-back: min h = 0.0 exactly. |
| 3 | Permanent release, per member, d=1,2,3 | PASS | ensembles d=1,2,3 with 5 members (different mass/theta/V0/psi): each member bit-identical to its solo run. Parabola test through the pad passes. |
| 4 | No `rail_length` -> bit-identical to origin/main | PASS | Dumped `trajectory.y`, `t` and metrics for 9 configs (d=1,2,3 x rest / airborne / 3-member ensemble, 2001 steps) with `PYTHONPATH` = main repo src vs worktree src: 27/27 arrays `array_equal` (NaN-safe). Main repo `git diff origin/main -- src` is empty. |
| 5 | `rail_exit_speed` = actual release; never-leaves does not raise | PASS | vs analytic sqrt(2aL): 1e-11 rel. error, any step size (also L=1e-4 m with dt=0.1, L exactly on a grid point +-1e-15, +1e-9 relative). Never-leaves: metric = last-sample speed (0.0), no raise. |
| 6 | State layout, API, config schema, time grid unchanged | PASS | diff touches only the 6 listed files (+ new test); `run_flight` signature unchanged; output `t` is `array_equal` to the input grid for uniform, non-uniform and single-sample grids; shapes `(N,K,n_state)`. |
| 7 | Independent reference | PASS | table below |

### Reference (my own ODE, `scratchpad/ref.py`) vs library, fx27_pro54_flight.toml, d=3 via `api.run_simulation`

Reference: scipy DOP853, rtol 1e-11; rail ODE with hold-down + exit event at s=12 m, then planar gravity-turn ODE
(constant rho=1.2063, Cd=0.5, linear thrust interpolation, linear mass burn, constant g), event at AGL=0.

| Quantity | Developer claim | My reference | Library (my run) |
|---|---|---|---|
| rail exit speed (m/s) | 58.25 | 58.2511 (t=0.4081 s) | 58.2506 |
| max speed (m/s) | 327.29 | 327.2982 | 327.2930 |
| apogee AGL (m) | 3388.5 | 3388.4349 | 3388.4814 |
| impact time (s) | 54.22 | 54.2150 | 54.2154 |
| downrange (m) | 1128.7 | 1128.6363 | 1128.6817 |
| theta at release (deg) | 84.0 | 84.0 | 84.0 (min over first 0.5 s 83.92, natural gravity turn) |

Residual differences (5e-5 relative or less) are consistent with fixed-step RK4 at dt=0.01 and a discontinuous thrust-sample kink.
Time samples (lib vs ref): t=10 s x 297.703/297.705, h 2255.93/2255.95, V 172.336/172.332.

## Probes

1. **Short rail** (L=1e-4 m, dt=0.1, d=1,2,3): exit speed equals sqrt(2aL) to ~1e-10; finite states. OK.
2. **Release exactly on a grid point** (L = a dt^2/2, +-1 ulp-ish, +1e-9): exit speed error <= 7e-12; end state unchanged. OK.
3. **Elevation 90 / 45 / 1 / 0 deg**: exit speed matches analytic (1e-12); theta stays at the rail value until release; no NaN. el=0 with no thrust stays held. OK.
4. **Mixed ensemble** (5 members: mass 5..60 kg, theta 45..89, V0 0..20, psi, one never leaves): `array_equal` to solo runs for d=1,2,3. OK.
5. **Slide-back clamp** (thrust burst 0.25 s then 0): peak travel along rail error vs analytic is first-order in dt and comes from the thrust discontinuity, not the clamp (peak h 1.8095/1.9098/1.9304 at dt 0.05/0.01/0.002 vs analytic 1.9356). Returns to the pad, never below (min h = 0.0), V reset to 0 (inelastic "landing", ~6 m/s of kinetic energy discarded): physically sensible for a pad. Second burst re-lifts the vehicle correctly. Drag opposes V in both signs (slide-back min V -2.88 with strong drag vs -6.11 without; unit-tested directly). OK.
6. **`rail_length` + non-rest/airborne `y0`**: see m-1.
7. **Runtime**: see m-3.
8. **Mutation check of the new tests** (my own monkeypatch plugin, not committed):
   - fix disabled (plain M1 integration): 13 of 16 tests fail. Good.
   - release refinement disabled: 7 fail. Good.
   - post-step clamp disabled: 1 fails (slide-back test). Good.
   - RHS hold-down disabled: **only 1** of 16 fails (`test_reference_error_shrinks...`): see gap G-1. With my new file 9 more fail.
   - "re-capture" mutant (release flag never cleared): run did not terminate in ~10 min and was killed; inconclusive, not counted. The permanence parabola test is exact (atol 1e-9) and would fail on any capture at the pad.
   - Tautology review: the independent-reference tests use hand-written scipy ODEs (not library RHS): not tautological. `test_vehicle_is_held_on_the_pad_...` uses `assert_array_equal` against H0/0: strict. Slightly loose: `test_reference_error_shrinks_with_the_step_size` (errors[2] < 5e-3) and `rel=1e-4/1e-5` tolerances are justified by the observed 5e-5 residual.
9. **Docs vs code**: `rail.tex` eq:rail:kinematics/along/holddown match `make_point_mass_rail_rhs` (hold condition `V<=0 & s<=0 & F_par<=0`, drag sign, locked attitude); `Implements:` tags present and `tests/test_model_docs.py` passes. `metrics.tex`, `metrics/flight.py::rail_exit_speed` and `run_flight` docstrings agree with the code.

## Defects (all minor)

- **m-1 (minor) `simulations/flight.py:~249` (`run_flight` rail branch): airborne / non-rest `y0` with `rail_length` is now captured on a "rail"**, a behaviour change for any existing direct caller that passes `rail_length` with a flying state. The docstring says `y0` is "the ignition pose", but not that a state with V<=0 and a non-positive force is frozen. Repro (d=2, y0: h=5000, theta=84 deg, mass 5, thrust 0, dt 0.01, 5 s, `rail_length=12`):
  - V0=0: library holds h=5000.000, V=0 (before / without `rail_length`: free fall to h=4877.4, V=-49.0).
  - V0=-50 (descending): h stays 5000.000 and V stays -50.000 forever (inconsistent state: V is non-zero but h is frozen). Without `rail_length`: h=4628.8, V=-98.9.
  - V0=+100: not frozen, but theta is locked at 84 deg for the first 12 m of travel (h_end 5374.742 vs 5374.678 without rail).
  No caller in `src/` passes `rail_length` with such a state (only `run_flight_from_scenario`, which starts at rest); `tests/` pass. Suggest: document explicitly, and/or zero `V` when held with `V<0`.
- **m-2 (minor) `simulations/flight.py:_integrate_with_rail`: `rail_length <= 0` (direct `run_flight` call) reproduces the original bug.** Repro (d=2, y0 rest at 84 deg, fx27 curve): `run_flight(layout, y0, np.linspace(0,3,301), rail_length=0.0, ...)` -> theta max 87.8725 deg (also for -1.0). Config forbids it (`Site.rail_length` has `gt=0`); direct callers are not validated. Suggest a `ModelError` or a documented precondition.
- **m-3 (minor, claim not reproduced) held-forever runtime**: 12,000 steps, d=3, N=1, mass 60 kg: **3.31 s** (plain run on same inputs 4.56 s); N=50: 5.10 s (plain 3.71 s). One held member among 50 over 12,000 steps: 6.57 s; normal N=50 flight with rail: 4.75 s. Not slower than the plain integration in the N=1 case, but not ~1 s on this machine.
- **m-4 / G-1 (minor, test gap) RHS hold-down not isolated by the developer tests**: the post-step clamp (`travel < 0 -> reset`) masks a missing RHS hold-down in every `run_flight`-level test except the convergence one. Closed by new `tests/unit/dynamics/test_rail_rhs_holddown.py` (11 tests: V stage values 0 / -1e-3 / -2.0 held in d=1,2,3, mass burn, no hold off the pad or with positive force, drag sign in both directions). Passes on the fix; 9 of 11 fail when the hold is disabled.

Informational: the `rhs_point.py` docstring says "the launch is therefore never run through M1 from rest"; this is true only for runs with `rail_length` (all scenario runs). A direct `run_flight` without `rail_length` still integrates M1 from rest, as before (bit-identical, by design AC4).

## Added tests

- `tests/unit/dynamics/test_rail_rhs_holddown.py` (new, 11 tests, no project names; ruff clean; `tests/test_layering.py` passes).

Scratch scripts (not in repo): `scratchpad/ref.py` (reference), `probe.py`, `dump_norail.py`, `mutplug.py`.

---

## Vertical descent fix (commit 041c37b: drag opposes motion when V < 0)

### Кратко (RU)

- Вердикт: PASS. Дефектов blocker/major нет. При V>=0 результаты побитово совпадают с предыдущим коммитом; вертикальный полёт FX27 (90 градусов) завершается и совпадает с моим независимым scipy-эталоном (апогей +0.048 м, касание +0.0003 с, скорость +0.007 м/с).
- Ограничение шага 0.01 с подтверждено количественно: максимум 0.015 с по времени падения и 0.8 м по дальности при 89.995-89.998 градусов; апогей и скорость удара не затронуты. Новые тесты осмысленные (мутации ловятся). Полный прогон: 403 passed, ruff чисто.

### Results (English)

Verdict: **PASS**. Full suite `403 passed` (93 s); `tests/test_model_docs.py` 20 passed; `ruff check` clean; `ruff format --check` clean (140 files).

1. **Bit-identity for V >= 0**: old `rhs_point.py`/`trajectory.py` taken from `HEAD~1` into a scratch copy of `src` (`scratchpad/old/src`, selected through PYTHONPATH; verified via `rocket_physics.__file__`). `np.array_equal` old vs new: d=1 (ascent, V>0 throughout), d=2 and d=3 (batch of 4 members, 30/60/84/89 deg, full flight incl. descent), FX27 84/60/45 deg with rail (12001 steps): **all True**.
2. **FX27 at 90 deg** (own integration: scipy DOP853, rtol 1e-11, Cartesian (x,z,vx,vz) form after a 1D rail phase, thrust interpolated from the TOML samples, quadratic drag against the velocity vector, linear mass flow): reference apogee 3428.948 m AGL, impact 54.5536 s, speed 186.681 m/s; library 3428.996 / 54.5540 / 186.688. Differences 0.048 m, 0.0003 s, 0.007 m/s (same 0.05 m RK4 apogee offset as at 84 deg in the previous QA pass). Matches the requested ~3429.0 / ~54.56 / ~186.7.
3. **Angle sweep** (library minus reference; apogee diff is a constant 0.048 m and speed diff a constant 0.007 m/s for every angle):

   | elevation | ref downrange m | dt_impact s | d_downrange m |
   |---|---|---|---|
   | 90 | 0.000 | +0.0003 | 0.000 |
   | 89.99999 | 0.002 | +0.0003 | 0.000 |
   | 89.9999 | 0.019 | +0.0003 | 0.000 |
   | 89.999 | 0.192 | +0.0017 | -0.085 |
   | 89.998 | 0.383 | +0.0150 | +0.804 |
   | 89.995 | 0.958 | +0.0097 | +0.766 |
   | 89.99 | 1.916 | +0.0012 | +0.273 |
   | 89.985 | 2.875 | +0.0006 | +0.139 |
   | 89.98 | 3.833 | +0.0004 | +0.062 |
   | 89.95 / 89.9 | 9.58 / 19.16 | +0.0003 | +0.001 |
   | 89 | 191.499 | +0.0003 | +0.008 |
   | 84 | 1128.636 | +0.0003 | +0.045 |

   The limitation is real and bounded: worst case at ~89.998 deg, 0.015 s on impact time (0.03% of 54.5 s), 0.8 m on downrange (the true downrange there is 0.4 m, so a large relative but tiny absolute error: the whole flight is within ~1 m of the pad). Apogee and impact speed are **never** materially wrong. No angle gives a materially wrong flight. Verdict on the limitation: acceptable, documented in the test comment; informational, not a defect (see m-5).
4. **Dimensions and ensembles**: exactly vertical flight with quadratic drag, d=1, 2, 3 give identical apogee 1695.4876 m (reference 1695.4876) and impact speed 114.694 m/s (reference 114.691; grid-quantised impact time 33.24 vs 33.2366 s). Mixed batch in one `run_flight` call (d=3, angles 90, 89.9999, 89.99, 89, 84, 45): every member **bit-identical** to its single run, all finite, no step failure. (`api.run_simulation` has no ensemble yet: `run_flight` batch used.)
5. **Mutation check of the new tests** (scratch copies of `src`, not committed): fix reverted (`HEAD~1`) -> 8 of the new tests fail (RHS d=1/2/3, magnitude, terminal-velocity d=1/2/3, exact-vs-near); drag receives signed `v` instead of `abs(v)` -> `test_drag_receives_the_speed_magnitude...` fails; `np.sign(v)*D` instead of `np.where(v<0,...)` -> `test_drag_at_v_zero_is_passed_through_unchanged` fails. Tests are meaningful, not tautological (terminal velocity compared to the analytic `sqrt(mg/k)`).
6. Docs: `flight.tex` change passes `test_model_docs.py`; `Trajectory.speed` docstring now says V is signed (note for consumers: `abs` needed on exact-vertical descent).

### Defects

- **m-5 (minor, test gap, not fixed)**: no test covers the combination rail phase + exact 90 deg through `api.run_simulation` (my manual run works: exit speed fine, flight completes). The existing tests use `run_flight` without `rail_length`. Suggest a small FX27-like scenario test at `rail_elevation = 90`, asserting completion and `apogee` within a few cm of the analytic/independent value. Not added: it would need a fixed reference value; the independent numbers are given above (3428.948 m AGL, 54.5536 s).
- Informational: the near-vertical 89.99..89.999 deg window has up to 0.015 s / 0.8 m error from the unresolved theta flip (fixed 0.01 s RK4); no action required.

Scratch (not in repo): `scratchpad/sweep.py` (reference + sweep), `bitid.py` (old-vs-new), `mix.py` (d and ensemble), `mA/`, `mB/` mutants, `old/` previous source.
