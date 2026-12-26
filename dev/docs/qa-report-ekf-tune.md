## Кратко (RU)

- QA коммита 3a620a1 (ekf-tune): вердикт PASS, блокеров и серьёзных дефектов нет.
- Якобиан F согласован с серединным strapdown (конечные разности, 20 случайных состояний, dt до 0.02, omega до 100 рад/с, 15 и 16 состояний).
- Ковариация выставки симметрична и PSD для всех наклонов (0..90 град, включая 89.999), с магнитометром и без, при вырожденной геометрии поля.
- Конфигурации 15/16 состояний и без барометра работают в point/planar/6DOF; `baro_bias_state=true` без барометра даёт ясный ConfigError.
- Независимый N=20 (planar, seeds 7000-7019): NEES положение 0.77/1.00/0.83, скорость 0.70/0.91/1.17, ориентация 0.94/0.99/1.09 - согласуется с заявленным N=100.
- Минор: проверка F на bias гироскопа только первого порядка по dt (документировано); NEES положения на площадке 0.32 (консервативно).

# QA report: ekf-tune (commit 3a620a1)

Env: stage4-aero venv, PYTHONPATH = ekf-tune/src (verified `rocket_physics.__file__` in the ekf-tune tree).

## (a) Jacobian F vs finite differences of `propagate_nominal`

New tests: `tests/unit/estimation/test_ekf_tune_qa.py::test_transition_matrix_matches_finite_differences` (and `test_position_velocity_wrt_gyro_bias_is_first_order`).
Random states (20 per case, random attitude, biases), error state perturbed with `inject`, error of the perturbed vs base propagation via `error_state`, eps 1e-6.
Cases: (dt, omega) = (5 ms, 3), (5 ms, 30), (1 ms, 100), (20 ms, 3), (10 ms, 0 rad/s); 15 and 16 states. PASS: pos/vel/att vs pos/vel/att/accel-bias columns agree to rtol 1e-3; gyro-bias columns (first-order in dt by design, `R_skew_f_gyro`) agree within 30% relative at omega dt = 0.15 and the whole matrix to 5% of its max entry. No defect.

## (b) Pad covariance

Tests `test_pad_covariance_is_symmetric_psd_*`, `test_degenerate_field_geometry`, `test_field_parallel_to_gravity_in_body`.
Rail elevation 90, 89.999, 89, 85, 60, 30, 5, 0.5, 0 deg; with magnetometer (15x15 and 16x16) and without (pad_roll_deg); vertical field and horizontal-only field; magnetometer parallel to gravity. All finite, symmetric, min eigenvalue >= -1e-9 * max. Degenerate geometries raise (AlignmentError/ValueError) or give PSD. PASS.

## (c) Configurations (scratch script, flights of 8 s, noise on)

| model | default | baro_bias_state=false | no barometer | true | true, no barometer |
|---|---|---|---|---|---|
| point | 16 sigma cols | 15 | 15 | 16 | ConfigError |
| planar | 16 | 15 | 15 | 16 | ConfigError |
| 6dof | 16 | 15 | 15 | 16 | ConfigError |

All finite, position error max 0.68-0.75 m. Indexing is by `error_dim` (`ERROR_STATE_NAMES[:dim]`, to_cg uses `eye(n)`, replay and ZUPT run inside these flights with GPS latency 0.05 s and replay on). PASS.

## (d) baro_bias_state=true without barometer

`ConfigError: avionics.ekf.baro_bias_state needs [avionics.barometer]` - clear. PASS.

## (e) TOML / serialization

Tests `tests/unit/config/test_ekf_baro_flag_qa.py`: absent key -> None, false/true parse, `model_dump` and JSON round-trip keep None, junk (2, "none") rejected. Observation: pydantic lax mode accepts the string "yes" as True (pre-existing behaviour of all bool flags, not a regression). `examples/demo_avionics.toml` and `tests/data/avionics_block.toml` still set `true` explicitly (fine, and now redundant with the default). PASS.

## (f) Independent N=20 (planar, seeds 7000-7019, noise on)

Using the study's own `fly_one`/`nees_table`. NEES per dof, burn/coast/descent:
position 0.77/1.00/0.83 (reported N=100: 0.85/1.05/1.08), velocity 0.70/0.91/1.17 (0.74/0.91/1.08), attitude 0.94/0.99/1.09 (0.95/1.04/1.00). NIS 0.90-1.09 for baro, GPS position/velocity, magnetometer in all phases. The N=20 95% band is about 0.75-1.30, so every value except none is inside (position burn 0.77, velocity burn 0.70 slightly low: conservative side, as reported). Pad position NEES 0.32 (prior-dominated, conservative; not claimed in notes). Claims reproduced in spirit. PASS.

## (g) Regression

Targeted: tests/unit/estimation, golden point, test_model_docs, new QA tests: 157 passed. `ruff check .` clean after removing an unused import in my own test; `ruff format --check` clean. Full suite (serial, shared machine): 1839 passed, 15 skipped, 25 deselected (perf/crosscheck/validation), 3 warnings, 19:42 min. Green.

## Defects

None blocker / major. Minor / observations (no action required):
- m1: gyro-bias columns of F in the position/velocity rows are first order in dt (R_skew_f_gyro = dt/2 R[f]x); error at omega dt 0.15 is up to ~30% of that small term. Acceptable, documented.
- m2: `demo_avionics.toml` sets `baro_bias_state = true` explicitly; could be dropped as redundant (cosmetic).
