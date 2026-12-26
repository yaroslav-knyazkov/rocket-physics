# QA report dof-ekf, batch 2 (DE-A3, DE-A4, DE-B1, DE-E2, DE-E3 + rebase onto flight-export)

## Кратко (RU)

- Вердикт: **не принято**, один блокер на стыке после rebase.
- Блокер B2-D1: `flight_columns` / `write_flight_csv` падают на **любом** полёте (даже point), `AttributeError: 'dict' object has no attribute 'shape'`. Причина: `FlightHistory.body` (dict, новое поле от DE-A4) попало в обход `dataclasses.fields(history)` в `csv_export._sources`. Красные: 13 существующих тестов `test_presentation_csv.py`/`test_qa_flight_export.py` и 8 моих.
- D2 из QA flight-export для planar и 6dof **не воспроизводится**: слои `pos, vel, mass, quat, omega`, первые 7 колонок точечные; тест это закрепляет. Для произвольных слоёв остаётся латентным (minor).
- Мелкие: planar с огромным `C_mq` даёт сырой `ValueError` вместо читаемой ошибки (B2-D2); отрицательное осевое сопротивление при полёте хвостом вперёд (B2-D3) ограничено: у apogee, 0.33 с, q менее 10% максимума.
- Графики (matplotlib) в этом venv не установлен: тесты графиков пропущены, на planar/6dof не проверены.
- Остальное (аналитика маятника, 6DOF=planar, знаки, защиты шага, парашют, TRIAD, replay) зелёное.

## Scope and environment

- Tree: `wt/dof-ekf`, rebased onto main. `rocket_physics.__file__` confirmed under the worktree `src`. No other pytest was running.
- Interpreter: `stage4-aero/.venv` (no `matplotlib` installed there, so plot tests skip: 7 skipped).
- Full run: first pass with `-x` stopped at `test_presentation_csv.py` (1 failed, 1422 passed, 7 skipped, 19:41). To avoid a second 20 min run, the remainder was run without `-x` over `tests/unit/test_*.py tests/test_*.py` (21 failed, 298 passed, 8 skipped, 1 xfailed). Every one of the 22 distinct failures has the same root cause (B2-D1). `tests/test_model_docs.py` passes.
- `ruff check .` clean, `ruff format --check .` clean (317 files, including the new QA test file).
- DE-B2 files were ignored as asked (`test_rigid_body_analytic.py` additions pass in the first run).

## Defects

### B2-D1 (blocker): CSV export is broken for every flight after the rebase

- Where: `src/rocket_physics/presentation/csv_export.py` `_sources` iterates `dataclasses.fields(history)` and yields every field; the new `FlightHistory.body: dict[str, ndarray]` (DE-A4) is yielded as a dict, then `_split` does `values.shape[1:]`.
- Steps: `api.run_simulation("flight", demo_config)` (even `dynamics = "point"`), then `presentation.csv_export.flight_columns(result)` or `write_flight_csv`.
- Expected: columns as before for point; for planar/6dof additionally the state columns `q_0..q_3`, `omega_x/y/z` and the body series (`alpha`, `beta`, `alpha_total`, `x_cg`, `x_cp`, `static_margin`, ...).
- Actual: `AttributeError: 'dict' object has no attribute 'shape'` (csv_export.py:190).
- Failing: `test_presentation_csv.py` (12 tests), `test_qa_flight_export.py::test_csv_values_match_an_isa_computed_here`, and 8 tests in `tests/unit/test_qa_dof_batch2.py`.
- Suggested fix: yield `history.body` entries as separate sources and skip the `body` field itself (the same for `to_dict`, which already merges). Plots/`FlightInfo` use `history` attributes directly, so they are likely fine, but could not be run (no matplotlib).

### B2-D2 (minor): planar flight with a huge `C_mq` ends in a raw numpy error

- Steps: demo planar scenario with `rocket.rigid_body.c_mq = -1e6`.
- Expected: a readable `ModelError` with the `max_step` fix, as 6DOF gives (`rate * dt = 10.36 (limit 1). Set integration.max_step to at most 0.0010 s.`).
- Actual: `ValueError: Found zero norm quaternions in quat.` The damping guard is 6DOF only (de-b1-notes, "planar behaviour is unchanged"). The pitch stiffness guard (omega_n dt) does work for planar.
- Pinned by an `xfail(strict=True)` test; it turns red when fixed so the marker is removed.

### B2-D3 (minor, informational): axial force for flow from behind

- A4 risk checked. `C_A = C_D0` for every angle by default, `F_A = -q S C_A e_x`, so with `alpha_t > 90` the axial force points along the motion (negative drag). Demo planar ballistic flight, no chute, calm air: `alpha_total` peaks at 93.8 deg, over 90 deg for 0.33 s (t = 4.80..5.13 s, at apogee), dynamic pressure there below 10% of the flight maximum; the run warns ("flew tail-first"). With an 8 m/s headwind alpha_t never exceeds 85 deg. Landing speed planar 28.7 m/s vs point mass 33.5 m/s (calm), 31.1 vs 31.0 (wind): expected from weathercocking, not a defect. Severity is low for stable rockets; it would matter for an unstable or tumbling rocket. Pinned by `test_tail_first_flight_near_apogee_is_brief_and_slow`.

### Flight-export D2 (re-assessed): not a defect for planar/6dof

`FlightHistory` reads columns 0:3, 3:6, 6. Layouts are `pos, vel, mass, quat, omega` (types/state.py), so those columns are the point-mass ones for every layout now in the code; mass is in column 6, quaternion after it. The CSV state columns come from `layout.slices`, so they are right. Remains a latent risk only for a future layout that reorders the first seven columns; the test asserts `slices["pos"/"vel"/"mass"] == 0:3/3:6/6:7` so a reorder fails loudly.

## Independent checks

| Check | Result | Evidence |
|---|---|---|
| Planar vs pitch-oscillator analytic | pass | `tests/analytic/test_rigid_body_analytic.py` frequency/decay to 1e-3 (existing, passes) |
| 6DOF equals planar without crosswind | pass | `test_flight_6dof.py` (rtol 1e-9) and QA `test_planar_and_6dof_csv_agree_without_crosswind` (blocked by B2-D1 until fixed; landing points identical to 1e-12 in the probe: east 19.46 m, 8.36 s, both) |
| Restoring moment and damping signs | pass | `test_loads.py` (cp aft, cp forward, yaw, damping opposes rate, jet damping) |
| Step guard pitch (omega_n dt) | pass | readable: "omega_n = 11.6 rad/s ... Set integration.max_step to at most 0.0259 s" for planar and 6dof |
| Step guard roll/pitch damping (lambda dt) | pass for 6DOF | `c_lp = -1e5`, `c_mq = -1e6` give readable `ModelError` with the step to use; planar not guarded (B2-D2) |
| Missing `c_lp` (6dof), missing `c_mq` | pass | clear `ConfigError` naming the field |
| Canopy switches to point mass | pass | `test_flight_planar.py::test_a_canopy_releases...`; 6DOF note D8 |
| Tail-first warning | pass | warning emitted; see B2-D3 |
| TRIAD on a vertical rail | pass | `test_alignment.py::test_vertical_rail_has_no_singularity...` |
| Replay equals on-time update | pass | `test_ekf_replay.py::test_replay_equals_an_update_at_the_true_time` |
| ReplayBufferError path | pass | `test_fix_older_than_the_buffer_gives_a_readable_error`, `test_without_a_buffer_...` |
| Planar/6DOF CSV, FlightInfo, plots | **blocked** | B2-D1; plots not runnable here (no matplotlib) |

## Tests added

`tests/unit/test_qa_dof_batch2.py` (new, 8 tests plus parametrisation): CSV columns on point/planar/6dof (including `q_*`, `omega_*`, body series), point columns read from layout slices, CSV against the raw trajectory, planar equals 6dof CSV, 6DOF damping guards, planar damping guard (xfail strict, B2-D2), tail-first bounds. Currently 8 red because of B2-D1; they go green with that fix.

## Status

Not accepted until B2-D1 is fixed. After the fix: re-run `tests/unit/test_presentation_csv.py`, `tests/unit/test_qa_flight_export.py`, `tests/unit/test_qa_dof_batch2.py`, and the plot tests in an environment with matplotlib.
