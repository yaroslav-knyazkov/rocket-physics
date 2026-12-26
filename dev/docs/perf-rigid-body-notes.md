# Performance of rigid-body (planar / 6DOF) flights - notes

## Кратко (RU)

- Профилирование планарного полёта (демо-ракета, 10 с, 1000 шагов RK4, `max_step` 0.01 с) и дешёвые безопасные ускорения из QA batch 3.
- Результат: 10.1 -> 6.3 мс на шаг по реальному времени (x1.6); под cProfile 18.7 -> 8.8 с (x2.1). Цель x2 по реальному времени не достигнута: остаток размазан по ~600 мелким вызовам numpy на один вызов правой части; дальше нужен специальный скалярный планарный RHS (смена дизайна).
- Точечные голдены не менялись (bit-identical); планарные результаты меняются на уровне округления (апогей 1548.364003343 м -> ...342 м).
- Также: B3-D1 (ложное предупреждение tail-first с рельсы) и B3-D2 (текст demo_planar) исправлены.

## What was measured

Planar demo flight (`examples/demo_6dof.toml`, `dynamics = "planar"`, 10 s, 1000 RK4 steps, 3908 RHS calls),
`time.perf_counter` around `api.run_simulation`, same machine, old and new code alternated:

| | ms per step | note |
|---|---|---|
| before | 10.1 (13.3 under a busier machine) | QA measured 13 |
| after | 6.3 | x1.6 wall |
| cProfile total before / after | 18.7 s / 8.8 s | x2.1 (the profiler weights call counts) |

Apogee 1548.3640033427 -> 1548.3640033418 m (round-off).

## Changes (each a named helper with its reason)

| Change | Where | Effect |
|---|---|---|
| Body-component normal-force terms cached (`body_normal_terms`), exact | `openrocket/normal_force.py`, `lifting.py` | removes the `scipy quad` calls at every RHS call |
| `C_Na(Ma)`, `x_cp(Ma)` tabulated at init on 30001 points of 0..3 and interpolated (`np.interp`); outside 0..3 or NaN falls back to the exact build-up (same errors) | `BuildupLiftingAero` | error measured 2.6e-9 relative (bound tested at 1e-6, `test_the_tabulated_buildup_stays_within_1e6_of_the_exact_one`) |
| `cross(a, b)` explicit arithmetic instead of `np.cross` | `dynamics/axis.py`; used in `loads`, `rotational`, `attitude` | np.cross was 16 % of the run |
| `rotation_matrix` written out in numpy; the scipy route kept as `rotation_matrix_scipy` for tests | `dynamics/attitude.py` | scipy `Rotation` object per call |
| `quat_from_matrix` as Shepperd in numpy; scipy kept as `quat_from_matrix_scipy` for tests | `dynamics/attitude.py` | used by `hold_in_plane` every step |
| `check_rigid_step`: pitch and damping checks from one air/mass evaluation | `rigid_body.py`, `models.py` | one `air_around` + `mass.at` less per step (the check is already once per step, not per RK4 stage) |
| `v_body` computed once in `total_loads` and passed to `_normal` | `loads.py` | one `to_body` less per call |
| `MassProperties.at` writes the diagonal tensor out (offset on the axis); equal to `inertia_tensor` (tested with `array_equal`) | `models/mass/properties.py` | no eye/outer/broadcast |
| ISA `state`: one-layer fast path (no masks); bit-identical | `models/atmosphere/isa.py` | shared with the point mass; goldens green |
| thrust arm filled in place instead of `np.stack` | `loads.py` | |

Decision touched: the attitude module docstring said "R(q) wraps scipy (Option B)". `rotation_matrix` and
`quat_from_matrix` are now plain numpy, cross-checked against scipy in `tests/unit/dynamics/test_attitude.py`.

## What is left (profile after, 10 s flight, 8.8 s under cProfile)

Diffuse: `rotation_matrix` 5 %, `cross` 7 %, `isa.state` 8 %, `zeros_like` (56k calls) 5 %, `einsum` 3 %, `_normal` 9 %,
`flow_angles` 5 %, atmosphere+surroundings 14 % together, `check_step` 8 %, `hold_in_plane` 5 %. About 600 Python-level
calls per RHS call remain, each on a (1, 3) array. Another x1.5-2 needs a dedicated planar RHS on scalars (plain `math`),
a design change not made here. A controller flying to apogee should still pass `stop_at="apogee"`.

## B3 items

- B3-D1: `_warn_about_the_body` counts only samples off the rail with Mach above 0.01 (`_MIN_MACH_FOR_ALPHA_WARNING`);
  tests in `tests/unit/simulations/test_warn_about_the_body.py`.
- B3-D2: `examples/demo_planar.py` text names the dropped crosswind and the instant weathercock of the point mass.
