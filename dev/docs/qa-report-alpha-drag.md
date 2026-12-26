# QA report: alpha-drag (commit 985af74, wt/alpha-drag, AD-1..AD-6)

## Кратко (RU)

- Вердикт: физика и конфиг реализованы корректно; блокеров нет. Один major: perf-тест планарного быстрого шага (>=3x) стабильно падает (~2.7-2.9x, 8 из 9 прогонов), на main он проходит (~3.0-3.3x, 1 флак из 6).
- Независимый пересчёт по Java/диссертации (множитель, K1-K3, квартика 0.9-1.5, p(Ma), C_N, x_cp) совпал с кодом до 1e-6; таблицы архитектора подтверждены.
- Быстрый и эталонный planar совпадают до 3.6e-16 (alpha 0..180, включая хвостом вперёд). Полный набор: 1886 passed, 15 skipped; validation/crosscheck: 24 passed, 2 skipped. Голдены point-mass без изменений. ruff check/format чисты.
- Минор: при Ma<0.05 (apogee-guard OpenRocket) C_N скачком падает на alpha=45 град (16.97 -> 3.74) и теряет симметрию alpha/pi-alpha; таблица осей `axial_table`, не доходящая до 180 град, падает только посреди полёта (сообщение в радианах); перекрытие легенды на панели CP.
- CRLF: 10 из 28 файлов в рабочем дереве целиком CRLF, но индекс LF + `eol=lf`, в коммите LF; повреждений кодировки нет.

## Verdict

PASS with one major defect (perf gate) and three minor ones. No blocker. Tests added by QA (59+5 = 64, all pass): `tests/unit/models/aerodynamics/test_qa_alpha_drag_independent.py` (36), `tests/unit/dynamics/test_qa_alpha_drag_planar.py` (28).

Env: `stage4-aero` venv, `PYTHONPATH=<worktree>/src` (verified `rocket_physics.__file__` is the worktree; note that `;` separators and Windows-style paths are required, a POSIX path silently falls back to another tree).

## Results by check

### (a) Independent oracle recompute (BarrowmanDragCalculator.java, FinSetCalc.java; numpy/scipy only, no project code on the oracle side) - PASS
- Axial multiplier: both PolyInterpolator polynomials re-solved with `np.linalg.solve` (cubic below 17 deg; quartic above with value/slope at 17 and 90 deg and curvature 0 at 90 deg), signed per `calculateAxialCD`. Agrees with `axial_multiplier` to 1e-9 at 0, 2, 5, 10, 15, 17, 20, 30, 45, 60, 80, 90, 100, 135, 170, 180 deg.
- K1-K3 closed form + fin slope: whole-rocket C_N at alpha 10 deg, Ma 1.5 / 2 / 3, rel 1e-6.
- Transonic fin slope: 5x5 quartic (subV, superV, subD, superD, P''(0.9) = 0) re-solved; C_N at Ma 0.5, 0.85, 0.9, 0.95, 1.0, 1.2, 1.4, 1.5, 1.6, 2, 3 rel 1e-6. A 4001-point Mach sweep 0.8..1.6 shows no jump at 0.9 or 1.5.
- p(Ma): thesis quintic re-solved from its six end conditions; matches architect §8.3 table (0.25 / 0.286696 / 0.352197 / 0.439424 / 0.462576 / 0.478885) to 2e-6 and the code to 1e-6.
- C_N and x_cp: independent body sin + Galejs (own quadrature of the Haack nose planform, A_plan, X_plan, slope station) + fin K1+K2a+K3a^2 with stall at 20 deg, x_cp as moment sum (only X_F uses the project p(Ma)). rel 1e-6 at (Ma, alpha) = (0.3,5), (0.3,10), (0.3,30), (0.95,10), (2,10), (3,10), (0.3,170).
- Five odd fin planforms (delta tip 0, very low AR, high AR no sweep, extreme sweep, rectangular): C_N, x_cp finite for Ma 0..3 and alpha 0..180, p(Ma) in [0.2, 0.6] and smooth.

### (b) Continuity, NaN, range - PASS (one design note, D2)
- 1801-point alpha sweeps 0..180 deg at Ma 0, 0.3, 0.9, 1.0, 1.2, 1.5, 2, 3: finite, C_N >= 0, no jumps (step 0.1 deg < 0.2), x_cp inside the rocket, C_N(pi-a) = C_N(a) to 1e-9 for Ma >= 0.05. 3001-point Mach sweeps at alpha 0, 0.5, 90, 180 deg: finite and smooth for Ma > 0.06.
- No NaN at alpha 0, 90, 180 deg, Ma 0, 1, 3.0 (MAX_MACH). Mach 3.01 / 3.5, negative and NaN Mach raise `ModelError` (D4 preserved) for `normal_force` and `normal_slope`.
- Axial multiplier on [-0.5, pi+0.5] rad (20001 points): finite, smooth, f(90 deg) = 0.

### (c) Moment consistency / static stability - PASS
- x_cp equals the moment sum / C_N of the oracle (above). Small-angle limit: C_N/alpha at alpha 1e-5 equals `normal_slope` (rel 1e-4) and x_cp equals the slope x_cp (1e-4 m) at Ma 0, 0.3, 0.9, 1.0, 1.4, 2, 3.
- Note D6: the small-angle slope itself is not "unchanged from before" in 0.9 < Ma < 1.5 (the straight line 1.0 -> 1.5 was replaced by the OpenRocket quartic, e.g. single fin Ma 1.2: 3.539 -> 3.873) and the fin CP now moves aft with Mach above 0.5. Both are specified (§5.3, §5.4); outside those bands the limit is identical. The two moved pins are documented.
- Pitch-moment sign: existing loads tests (restoring with CP aft, destabilising with CP forward) pass; the aft-CG tumbling run behaves physically (see g).

### (d) Fast planar vs reference - PASS equivalence, FAIL perf (D1)
- 28 new tests: one member at 25 pitch angles (-3.1..3.1 rad), many members, reversed velocity (tail-first), exact alpha = 180 deg; BuildupLiftingAero rocket U + OpenRocketAxial. Max relative difference 3.6e-16 (test bound 1e-11).
- `-m perf`: see D1.

### (e) Point-mass goldens - PASS
`tests/unit/simulations/test_golden_point.py` is in the full default run (no change). Full default suite (before QA tests were added): 1886 passed, 15 skipped, 25 deselected, 3 warnings (the tail-first warning text). `-m "validation or crosscheck"`: 24 passed, 2 skipped. `tests/test_model_docs.py` is part of the default run, green.

### (f) TOML / config - PASS (D3 minor)
Run through `api.run_simulation("flight", ...)` on `examples/demo_6dof.toml`:
- `axial = "table"` without `axial_table`: `ConfigError` 'axial = "table" needs an axial_table'. `axial_table` with `axial = "openrocket"`: clear `ConfigError`. Valid 0/17/90/180 deg table: flight runs (apogee 2413.8 with C_D0 ~ 0.4 table).
- alpha_deg up to 181, wrong row count, non-increasing Mach, unknown key, bad `axial` literal: all clear `ConfigError` at load.
- Table covering alpha only to 90 deg: accepted at load, calm flight runs; with 20 m/s crosswind raises `ModelError` mid-flight: "the axial table covers alpha 0..1.5708; asked for 9.87253e-07..1.5708. Extend the table (...)". Table starting at 5 deg: same error at the first sample. Mach-coverage ModelError is covered by the existing unit test (the demo flight never exceeds the Mach range I tried: a 0..1 table flew calm).

### (g) 6DOF crosswind and tumbling - PASS
- Demo, 120 s: planar calm 2023.607 (notes) / 6dof calm 2023.464 / 6dof 6 m/s 2033.624 / 20 m/s 1827.207 / 40 m/s 1670.601 (static-margin-at-rail-exit warning, expected). Planar ignores the across-plane wind (apogee 2065.081 for 6/20/40 m/s, as designed). No step-guard errors or NaN.
- Tumbling: cg_dry 2.3 m (unstable): 6dof and planar calm, apogee 176.6 m in both, alpha_max 179.8 / 180 deg, all state finite, warnings = unstable-at-rail-exit + tail-first (new wording). 6dof 10 m/s wind apogee 123.7 m, alpha_max 177.5 deg.

### (h) Input plots - PASS (D4 cosmetic)
`tests/unit/test_presentation_input_plots.py` 24 passed with the simulation-3 venv (`PYTHONPATH` set to the worktree). `examples/demo_input_plots.py` renders all five dashboards; the 6-panel aerodynamics dashboard (drag family, C_N slope, C_N(alpha), CP at 5/10 deg, static margin, f(alpha) 0..180 deg) looks correct: f(alpha) peaks 1.3 at 17 deg, 0 at 90, -1.3 near 163, -1 at 180; transonic shading 0.9-1.5.

### (i) Line endings / encoding - no damage
- 28 changed files, all valid UTF-8, no BOM, no mojibake (non-ASCII is only section signs and em dashes in comments, plus the Cyrillic RU summary of the architecture doc). 18 are LF in the working tree; 10 (`architecture-alpha-drag.md`, `de-a2.tex`, `de-a3.tex`, `lifting.py`, `presentation/__init__.py`, `input_panels.py`, `input_plots.py`, `test_openrocket_alpha_normal_force.py`, `test_openrocket_normal_force.py`, `test_presentation_input_plots.py`) are pure CRLF with no mixed lines. The index is LF for all 28 (`git ls-files --eol`: `i/lf`, attribute `eol=lf`), so commits are normalised and the diff is clean. `git diff --check`: one trailing blank line at EOF of `architecture-alpha-drag.md`. `ruff format --check` clean.

## Defects

### D1 - major - perf gate: planar step cost ratio below 3x
- Test: `uv run pytest -m perf tests/unit/simulations/test_planar_fast_flight.py::test_the_dedicated_planar_step_is_at_least_three_times_cheaper`.
- Expected: reference/fast CPU ratio >= 3.0 (acceptance (d)).
- Actual in the alpha-drag tree: failed 8 of 9 runs, ratios 2.89, 2.71, 2.85, 2.65, 2.55, 2.71, 2.59, 2.88 (e.g. `assert (3.703125 / 1.328125) >= 3.0`), one pass. Same test against `main` src: 1 fail of 5 (`3.5 / 1.1875` = 2.95), 4 passes (about 3.0-3.3). `process_time` granularity is 15.6 ms, so the test is noisy, but the shift is systematic (fast path ~1.3 s vs ~1.19 s on main, other agents' processes were running on the machine). The developer's note ("passes again after `limits=False`") holds only marginally.
- Hint: the extra cost is the per-stage `lifting.normal_force` (4 `np.interp` + 5 combine terms) in `planar_body.py`; profile the one-member float path.

### D2 - minor (needs a decision) - C_N jumps at alpha = 45 deg for Ma < 0.05; C_N(pi-a) != C_N(a) there
- Cause: the Galejs apogee guard mu = (Ma/0.05)^2 for alpha > pi/4 (architecture 5.2, OpenRocket SCC:184-194) uses the raw alpha, so it switches on at 45 deg and not at 135 deg.
- Observed (rocket U): Ma 0: C_N 16.97 (44.9 deg) -> 3.74 (45.1 deg), x_cp 0.90 -> 1.04 m; at 134.9 / 135.1 deg C_N = 3.73 / 3.73 but at 44.9 deg 16.97, and C_N(179.9) = 0.015. Ma 0.02: 17.0 -> 5.87. Continuous in Mach (mu = 1 at Ma 0.05).
- Impact: spec-conformant and OpenRocket-faithful, but it contradicts the notes' claim "C_N(pi - a) = C_N(a) exactly" (true only for Ma >= 0.05), and a tumbling rocket near apogee (Ma < 0.05 is a routine regime) sees a step in force and CP. No solver trouble seen. Decide: keep as OpenRocket (document it) or smooth the guard.

### D3 - minor - axial table not reaching 180 deg fails mid-flight, message in radians
- A table accepted at load with `alpha_deg` ending below 180 (or starting above 0) fails only when the flight reaches that angle, possibly minutes into a run. The `ModelError` reports "covers alpha 0..1.5708; asked for 9.87253e-07..1.5708" in radians while the TOML is in degrees, and the asked maximum rounds to the covered one, so the message reads as contradictory.
- Suggest: degrees in the message with enough digits, and/or a load-time warning when `alpha_deg` does not span 0..180 for a planar/6dof scenario.

### D4 - minor (cosmetic) - CP panel legend overlap
In `inputs_aerodynamics.png` the CP panel's legend overlaps the CG lines and the "subsonic / transonic / supersonic" labels (lower right). Move the legend or the region labels.

## Observations (no action required)
- D6 (above): the transonic small-angle slope and fin CP changed by design.
- With `normal_force = "table"` the C_N is still `slope * alpha` out to 180 deg (C_N(pi) = pi * slope, not symmetric, not zero); this is the table's documented small-angle contract, but together with the OpenRocket axial default a tumbling flight with a lift table gets an unphysical normal force.
- C_N(Ma) at alpha_f > 0 has a slope kink at Ma 1.5 (visible in the plot): the bridge end slope uses dK1/dMa only, as OpenRocket does.
- `mypy` not run (advisory, outside the gate).
- Plot tests: the simulation-3 venv resolves `rocket_physics` from the main repo unless `PYTHONPATH` is a Windows-style `;` list; with the plain POSIX form the import silently hits the wrong tree.

## Coverage assessment
AD-1 (multiplier), AD-2 (K1-K3, quartic), AD-3 (p(Ma), true MAC), AD-4 (C_N, x_cp, `LiftingAero.normal_force`, Mach > 3 error), AD-5 (loads, planar fast/reference, rigid_body aux), AD-6 (config, scenario) and the input plots are covered by the developer's tests plus the independent oracle and equivalence tests above. Not covered: a Monte Carlo ensemble with the new physics and a real motor-driven transonic tumble (Ma 0.9-1.5 with alpha > 20 deg); the tabulated-vs-exact error bound is the developer's own test.

## Re-check (commit 081fa42)

Final verdict: PASS, no open defects (D1, D3, D4 fixed; D2 kept by decision and documented).

- Float paths: new `tests/unit/models/aerodynamics/test_qa_alpha_drag_float_paths.py` (7 tests): `normal_force_float`, `axial_multiplier_float`, `OpenRocketAxial.at_float` equal the array paths to 1e-12 on a random (Ma, alpha) grid plus Ma 0, 0.05, 0.9, 1.5, 3 and alpha 0, 17, 90, 180 deg; Mach 3.0001, 3.5, -0.1, NaN, inf raise `ModelError` in both. The getattr fallback (TableLiftingAero / BodyDragAxial, no float methods) is exercised by the existing `test_planar_fast.py` equivalence tests (green); my 28 planar-equivalence tests (float path) still pass at ~3.6e-16.
- Perf (reference/fast CPU, quiet machine, 5 runs by the test's own `_fly`): 3.29, 3.22, 3.17, 3.28, 3.27 (fast ~0.80 s). `-m perf` test passed 5 of 5.
- D3: `AxialForceTable` rejects alpha_deg [0, 90] and [5, 180] at load, accepts [0, 180]; mid-flight message is now "covers alpha 0..180 deg; asked for 200.535..200.535 deg".
- D4: CP legend is below the axes, no overlap with the CG lines (regime labels still share the CG line at the panel bottom, accepted). Plot tests 24 passed; five dashboards render.
- Full default suite: 1987 passed, 15 skipped, 25 deselected. ruff check and format clean.
