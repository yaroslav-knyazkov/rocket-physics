# QA report: dof-ekf batch 1 (DE-T0, DE-A1, DE-A2, DE-S1, DE-E1)

## Кратко (RU)

- Вердикт: НЕ принято до правки трёх устаревших тестов (major, но только в тестах; прод-код дефектов не показал).
- Полный прогон: 1493 теста, 3 упали, 6 пропущено, остальные зелёные. ruff check и ruff format --check чистые.
- Три падения: два теста "dynamics != point -> ModelError M2/M3" (теперь конфиг сам даёт ConfigError про rigid_body, так как DE-A1 сделал блок обязательным) и один тест "supersonic reference -> ModelError" (DE-A2 намеренно разрешил Ма до 3). Разработчик не прогнал полный набор.
- Независимо проверено: золотые траектории точечной массы побитово совпадают с кодом ДО изменений (запущено на `git archive 61d7a7c`), якобианы EKF сверены конечными разностями, NEES осмыслен, статистика шумов проверяет числа спецификации, дозвуковые результаты нормальной силы побитово не изменились, непрерывность на Ма 1 есть, вне таблицы ModelError, конфиг и слои в порядке.
- Мелочи: NaN в Ма не отвергается; нет проверки Аллана для bias instability / RRW; границы NEES 8..24 широкие.
- Новые тесты не добавлялись: непокрытых критериев нет; чинить надо существующие три теста.

## Verdict

Not accepted until DEF-1 is fixed (three stale tests). No production defect found. Status: defects returned to developer.

## 1. Full suite and lint

- Python from stage4-aero venv, `PYTHONPATH=<dof-ekf>/src` (`rocket_physics.__file__` confirmed inside dof-ekf), `PYTHONUTF8=1`.
- Another session (flight-export) was running targeted presentation tests, not a full suite; went ahead (slow because of the load, ~12 min).
- First run used `-x`: 1163 passed, 6 skipped, 1 failed at 72 %. The rest of the suite (every file after the first failure, 27 files) was then run without `-x`: 324 passed, 3 failed.
- Total collected 1493; result: **3 failed, 6 skipped, 1484 passed**.
- `ruff check .`: all checks passed. `ruff format --check .`: 293 files formatted.

## 2. Defects

### DEF-1 (major, test-only) three tests contradict the intended new behaviour; the developer suite is red

| Test | Actual | Why stale |
|---|---|---|
| `tests/unit/simulations/test_flight_scenario.py::test_dynamics_other_than_point_fail_loudly[planar-M2]` | `ConfigError: dynamics = 'planar' needs: rocket.rigid_body (c_mq, ...); exactly one of motor.propellant_inertia ... or motor.grain ...` | DE-A1 makes the rigid-body block mandatory at validation, so the scenario never reaches `run_flight`'s "M2" `ModelError`. |
| same, `[6dof-M3]` | same with `'6dof'` | same |
| `tests/unit/test_qa_rp033.py::test_linearized_builder_refuses_a_supersonic_reference_loudly` | `Failed: DID NOT RAISE ModelError` | DE-A2 / D4 deliberately extends the fin slope to Ma 3; developer note says consumers now accept Ma <= 3, but this test was not updated (note claims "old `test_openrocket_tables` tests still pass", rp033 was missed). |

Steps: run the three node ids above on the branch HEAD. Expected: green after updating them (e.g. first two: supply a full rigid-body scenario and keep asserting the "M2/M3 not yet run" `ModelError`, or assert the `ConfigError` text; third: assert refusal only above Ma 3). Fix is the developer's (not mine: edits to existing tests that assert changed behaviour are a decision of the owner; I left them untouched).

### DEF-2 (minor) NaN Mach is accepted silently by `normal_force_coefficients`

`normal_force_coefficients(geometry, np.array([nan]))` returns without error (checked at HEAD); `-0.1` also passes. Out-of-range guard compares `> 3` only, so NaN slips through. Whether the base code behaved the same was not checked (base raised for Ma > 1 only). Low impact; suggest `np.isfinite` guard.

### Observations (not defects)

- Allan-variance test covers only the white-noise slope (-1/2); bias-instability flat floor and rate-random-walk (+1/2) slope are covered by variance tests (`test_random_walk_variance_grows_linearly`, Gauss-Markov autocorrelation) but not by an Allan plot. Acceptable.
- NEES bounds 8 < mean < 24 over 3 fixed seeds: deterministic (no flake), but loose; a 2x mis-tuned Q would likely still pass. Developer reports 11.7-20.3 per seed, mean about 15, so the filter looks consistent.
- Magnetometer only observes two attitude angles (developer note); fine for now, flag for DE-E3/E4.
- Transonic bridge (straight line Ma 1 to 1.5), Mach-independent fin CP and missing K_2/K_3 are unsourced (developer's own risk list); not testable here, needs the thesis.

## 3. Independent acceptance checks

(a) Point-mass goldens bit-identical and captured before the change: **PASS**. The golden npz and the refactor are in the same commit c9a01d7, so history cannot prove ordering. Verified independently: `git archive 61d7a7c src` (the pre-change tree, imported from the scratchpad, `rocket_physics.__file__` confirmed), ran all 7 scenarios of `tests/golden_point.py` and compared every array with `np.array_equal` against `tests/data/golden_point.npz`: 7 scenarios, 0 diffs. Pre-change code reproduces the stored goldens exactly, and HEAD reproduces them in the suite (`test_golden_point.py` green).

(b) EKF Jacobians and NEES: **PASS**. Measurement Jacobians (baro, GPS position, GPS velocity with gyro-bias coupling, mag, ZUPT) compared with central finite differences (eps 1e-6) on random nominal states, with and without baro bias. `F` compared with the true discrete propagation of perturbed nominal states (atol 1e-9) per error component, so it is not a copy of the implementation. NEES test: truth simulated with separately drawn sensor noise and bias random walk, error drawn from `P0`, baro/GPS/mag updates at different rates; truth and filter share only `propagate_nominal` (a tautology risk for the process model, but the Jacobian test checks `F` against it and the noise is independent). Also tests for outlier gating, symmetric/PSD covariance, snapshot/restore.

(c) Sensor noise statistics: **PASS**. White noise std = density / sqrt(dt) (5 sigma bounds, n = 50k), burn density only while burning, turn-on bias mean/std from 2000 seeds, Gauss-Markov std and autocorrelation at lag tau = e^-1, random-walk std = k sqrt(T) over 800 runs, Allan slope -1/2, independence from truth stepping rate, stream reproducibility by (seed, name). GPS: horizontal/vertical sigma, fix loss and reacquisition, stationary correlated error. Barometer lag/port error/quantisation; magnetometer hard iron/saturation.

(d) Normal force to Ma 3: **PASS** (my own script on the `_beta_fin_geometry(count=3)` fixture). Fin slope at Ma 0.999999 / 1.0 / 1.000001 = 28.799942 / 28.8 / 28.799959 (continuous at Ma 1); 1.5 gives 8.2 and 3.0 gives 3.24, linear bridge 1 to 1.5. Ma 3.0000001 raises `ModelError`. Subsonic slopes (101 Mach points, 3- and 4-fin, all components) from HEAD and from the pre-change tree are bit-identical (612 values `array_equal`). Table: no extrapolation, no end holding, `ModelError` outside the table (test_lifting_aero, parametrised). Note the bridge is steep (28.8 to 8.2 between Ma 1 and 1.5 for this fixture), a physical-model question for the thesis, not a code defect.

(e) Config: **PASS**. Both inertia sources refused with "exactly one"; neither source in 6dof names `motor.propellant_inertia` and `motor.grain`; all missing keys listed together with "How to fix" hint; planar does not require `c_lp`, 6dof does; point scenario needs no rigid-body block; grain core < outer diameter; table columns/monotonic Mach; table with build-up refused; round-trip. (Side effect: DEF-1.)

(f) Layering: **PASS**. `test_estimation_imports_no_control_dynamics_or_actuator_and_aero_models` exists and is green; `estimation/` keeps its own quaternion helpers. Layering and model-doc (LaTeX label) tests green in the full run.

## 4. Tests added

None. All criteria from the five tickets I checked are covered by existing tests; the only action needed is fixing the three stale tests (DEF-1).
