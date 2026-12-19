# QA report: physics-models (HEAD b769039)

## Кратко (RU)

- Полный прогон: 471 passed, 0 failed (по умолчанию без perf/crosscheck/validation). ruff check, ruff format --check, test_model_docs (20) - чисто.
- ISA до 84.852 км и выше: T, p, rho, a сходятся с USSA-1976 (геопотенциальные узлы: p до 6e-6, rho до 2e-5; геометрические 50-80 км: rho до 3e-5). Разрывов на границах слоёв нет (~3e-10). До 11 км результат побитово совпадает со старым классом.
- Дефолт `altitude_kind="geopotential"` при геометрической высоте состояния: ошибка плотности 0.015 % на 3 км, 0.19 % на 10 км, 2.2 % на 30 км (рекомендация: см. D-3).
- Гравитация, инерция, зерно, импакт, PressureCorrectedThrust: независимые проверки совпали (энергия в вакууме ~3e-13, инерция цилиндра численным интегрированием 1e-4 отн.).
- Дефекты: блокеров и major нет. Minor: NaN в сэмпле после касания земли превращает посадку в "не приземлился"; ISA для NaN-высоты даёт T=186.9 K вместо NaN; inf геометрической высоты -> NaN; скачок тяги в момент burn_time.
- Мутационная проверка: см. раздел 6.

## 0. Gates

- Full suite `.venv/Scripts/python -m pytest -q`: **471 passed in 122.8 s**, 0 failed/skipped/errors (default addopts exclude perf/crosscheck/validation).
- `ruff check .`: All checks passed. `ruff format --check .`: 150 files already formatted. `tests/test_model_docs.py`: 20 passed.

## 1. ISA (isa.py)

Reference values: USSA-1976 tables (from memory; geopotential table for layer nodes, geometric table for 0-80 km).

| check | result |
|---|---|
| Layer nodes H = 11, 20, 32, 47, 51, 71, 84.852 km (geopotential kind) | T exact to 1e-3 K; p within 6e-6; rho within 2.1e-5 (table rounding) |
| Geometric 0, 1, 5, 10, 50, 60, 70, 80 km | T exact; p within 7e-5; rho within 4e-5; a within 0.07 K-equivalent m/s (10 km: +0.069 m/s, my reference value rounding) |
| Geometric 20, 30, 40 km | matched the published geometric table after correcting my reference (my first table was geopotential: diff 1/2.1/3.8 % is exactly the H/h shift) - not a defect |
| Above 84.852 km | T = 186.946 K const, p decays exponentially, finite to 1e6 m (rho 1e-67), 0.0 at 1e8 m; shape-preserving for scalar, (0,), (3,4) |
| Continuity +-1e-6 m around each of the 7 layer edges | dT <= 6.5e-9 K; dp/p, drho/rho ~ 3e-10 (pure slope) |
| Below 11 km vs `HEAD~1` `IsaTroposphere` (200 004 heights from -500 m to 11 km, all four fields) | `np.array_equal` True, max rel diff 0.0 (bit-identical) |
| 11000 m exactly | rho same as old (0.36391765) |
| Below sea level | stays in layer 0, linear extrapolation: -5 km T 320.7 K, rho 1.93; -100 km T 948 K (non-physical but finite) |
| Huge altitude | 1e8 and 1e12 m: rho 0.0, T 186.946 |
| Edge | geometric kind: h = +inf -> rho NaN (inf/inf in H); h = -r0 singular; NaN altitude -> T = 186.946 K (not NaN) while rho/p NaN (see D-1, D-2) |

### Default `altitude_kind` (geopotential input, geometric state h)

Using geopotential reading for a true geometric h, error relative to `altitude_kind="geometric"`:

| h | rho | p | T |
|---|---|---|---|
| 3 km | -1.5e-4 | -1.8e-4 | -0.009 K |
| 10 km | -1.9e-3 | -2.4e-3 | -0.10 K |
| 30 km | -2.16e-2 | -2.10e-2 | +0.14 K |

Judgement: below the tropopause this is under 0.2 %, below the noise of the drag model; above 20 km it is 1-2 %+ and growing, a silent systematic bias. Since the flight state `h` is geometric, the default is correct only for the old tropospheric regime. Recommendation (decision for orchestrator, not a defect against the stated requirement): keep the default for bit-compatibility, but make flights that can exceed ~15 km set `altitude_kind="geometric"` (or flip the default and accept ~0.2 % change below 11 km). See D-3.

## 2. Inverse-square gravity

- Formula `g0 (R/(R+h))^2` verified: g(0) = 9.80665 exactly; at 10 km ratio -0.3128 % (exact 0.313 %); negative h (-1 km) gives 9.8097 (> g0); batch shape (2,3) preserved; config selectable (`gravity_magnitude.inverse-square` in registry; the registry test passes).
- Energy check, vacuum vertical flight, v0 = 3000 m/s, scipy DOP853 rtol 1e-12 with the model as g(h): `E = v^2/2 + g0 R h/(R+h)` drift 1.7e-14 (50 s), 2.7e-13 (400 s). Numeric apogee 494 444.92089 m vs analytic 494 444.92089 m (diff 1e-7 m).

## 3. Inertia and grain

- Hollow cylinder, m=7, ro=0.08, ri=0.03, l=0.9: numerical integration of 400x400x64 cells: Ixx 0.0255500 vs formula 0.02555 (1e-5 rel); Iyy 0.485272 vs 0.485275 (6e-6); products of inertia of the symmetric solid ~1e-20 (zero).
- Core burner: ri = ro (r_i=0.08) at m=0, ri = 0 at full mass; mass round-trip `pi rho (ro^2-ri^2) l` returns m exactly; mass above full raises `ModelError`; end burner l(m_full) = 0.9 m.
- `inertia_tensor` vs independent parallel-axis about the explicit centre of mass (non-diagonal inert tensor, off-axis offset): max diff 4.4e-16; symmetric exactly (0.0); eigenvalues all positive (0.032, 3.87, 3.97).
- Sign convention: off-diagonal shift is `-mu d_i d_j` (I_xy = -∫xy dm convention, tensor of `∫(r^2 1 - r r^T) dm`); -0.01875 observed = -mu*a*b. Consistent with docstring and with the diagonal-positive convention.
- Time arrays: (K,) propellant mass + (K,3) offsets -> (K,3,3), positive definite at every sample; (3,3) part tensors vs broadcast (K,3,3) give identical results; pitch inertia empty-propellant limit = inert inertia; m_s = 0 limit = propellant inertia.
- Edge: `reduced_mass(0.0, 0.0)` (plain Python floats) raises `ZeroDivisionError` (NumPy arrays give NaN). Zero total mass is not a physical state; noted only (D-5).

## 4. Impact metrics (impact.py)

Parabolic vertical flight h = 100 t - 10 t^2 (apogee 250 m at t = 5, ground at t = 10), V = 100 - 20 t (negative on descent).

| case | result |
|---|---|
| Vertical, last sample exactly on ground | t = 10, speed 100 (magnitude, positive), range 0 |
| Same, run continues below ground (12 samples) | same, t = 10, speed 100 |
| Inclined (x = 30 t) | x = 300, range 300, speed 100; d=3 layout identical |
| Batch: lands / stays up / flat at 0 / constant 50 | landed [T, F, F, F]; NaN in every field of the other three; apogee 250, 797.5, 0, 0 |
| Explicit `ground_height=0` with start 10 m above | interpolated t = 10.09, speed 101.8 |
| `ground_height` above the whole flight / start below ground_height | not landed, apogee AGL negative (-9750 / -250), no exception |
| Site elevation 1000 m (default ground = first sample) | identical to sea-level result |
| h = [0, 5, 0, -5] (exactly 0 at k) | impact at t = 2 (crossing counted when h_k > 0 >= h_{k+1}) |
| Coarse sampling t = [0, 5, 20], h = [0, 500, -300] | t = 14.375, speed 31.25: linear interpolation of both time and speed; documented chord approximation, error inherent in coarse output (not ballistic) |
| Apogee at last sample / one sample only | not landed, no exception |
| NaN before the crossing (sample 7 or 2) | impact still found (argmax lands on NaN but the search window includes the crossing); apogee_above_ground returns NaN (np.max propagates) |
| NaN **after** the crossing (sample 12 of 13) | member reported **not landed** (D-1) |

## 5. PressureCorrectedThrust

Base = ThrustCurve [0, 2, 2.5] -> [2000, 2000, 0] N, Ae = 0.01, p0 = 101325, pa = 1325 (correction +1000 N), burn_time 2.5:

| t | thrust |
|---|---|
| -1e-12 | 2000 (base only: the curve clamps to its first value before t=0; no correction) |
| 0 | 3000 |
| 1e-12 | 3000 |
| 2.5 - 1e-12 (and nextafter(2.5, 0)) | 1000 (base 0.0000x + 1000) |
| 2.5 exactly | 0 (correction off, base 0) |
| 2.5 + 1e-12 | 0 |

Scalar t with array p, array t with scalar p, (2,3) batch shapes, NaN t -> NaN: all fine. Observation: the correction switches off as a step at burn_time; with a base that ends at 0 N the total thrust drops from ~1000 N to 0 across one ulp, so an RK4 stage at the boundary sees the discontinuity (lowers local order for the step containing burnout, harmless for results at the 1e-3 level but worth knowing; D-4). Not wired into `flight.py` (only the docs mention it), so no integration effect yet.

## 6. Mutation check of new tests

36 hand-made mutants applied to a scratch copy of src+tests (the worktree was not touched), only the matching test file run per mutant (`-x`). **31 killed, 5 survived.**

| survivor | verdict |
|---|---|
| isa: `side="right"` -> `"left"` | equivalent (values are continuous at every node) |
| metrics: `apogee <= 0.0` -> `< 0.0` | equivalent (crossing test needs h > 0 anyway) |
| isa: r0 6356766 -> 6356000 (0.012 %) | effect < 1e-7 on rho at 30 km, below test tolerance; low value |
| isa: `np.maximum(index, 0)` -> `-1` (below-sea-level heights fall into the last layer) | **test gap**: no test with negative altitude (T-1) |
| impact: `ground_range = hypot(x - launch_x, ...)` -> `hypot(x, y)` | **test gap**: every test launches from x = y = 0 (T-2) |

All other mutants (layer lapse rates 20/47/71/84.852 km, H-h conversion sign, geometric switch, gamma, g exponent/sign/g0, parallel-axis square, tensor sign, reduced mass, grain 1/4, 1/12, 1/2, core-burner sign and overfill guard, end-burner area, impact apogee start, abs on speed, `<=` at ground, pad ground level, interpolation fraction, AGL subtraction, pressure-correction `>=`/`<` boundaries, correction sign) were killed.

## Defects

No blocker, no major.

| id | sev | where | steps | expected / actual |
|---|---|---|---|---|
| D-1 | minor | `metrics/impact.py::_crossing` | Vertical run h = 100 t - 10 t^2, t = 0..12, set sample 12 (after the landing at t = 10) to NaN; call `impact(...)` | expected: landed at t = 10 (samples after impact are documented as meaningless). actual: `time = [nan]`, member reported not landed, because `np.argmax` returns the NaN index and the search window `after` starts there. Fix idea: `np.nanargmax`, and ignore NaN in the crossing mask. |
| D-2 | minor | `models/atmosphere/isa.py` | `Isa(IsaConfig()).state(np.array([np.nan]))` -> `ambient_temperature` = 186.946, `speed_of_sound` finite, rho/p NaN. With `altitude_kind="geometric"`, h = +inf -> rho NaN (inf/inf), h = -6356766 singular | expected: all four fields NaN for NaN altitude; actual: T and a look valid, so a NaN state is not caught by a T/a consumer. |
| D-3 | decision | `IsaConfig.altitude_kind` default | rho error of the default vs geometric: 3 km -0.015 %, 10 km -0.19 %, 30 km -2.2 % (p -0.018/-0.24/-2.1 %) | Orchestrator decision: keep default (bit-compat) and set geometric in flight scenarios above ~15 km, or flip the default. Not a defect against the stated acceptance. |
| D-4 | minor / note | `PressureCorrectedThrust` | thrust just before `burn_time` = 1000 N, at `burn_time` = 0 (curve ending at 0 N, correction +1000 N) | step in thrust at burnout; expected by the stated rule (burning only) but the base curve clamps to its first value for t < 0 (2000 N at t = -1e-12, a ThrustCurve property predating this change). Not wired into flight.py yet. |
| D-5 | minor | `models/mass/inertia.py::reduced_mass` | `reduced_mass(0.0, 0.0)` with Python floats | `ZeroDivisionError` (arrays give NaN). Zero total mass is unphysical; informational. |
| T-1 | test gap | `tests/unit/models/test_atmosphere_isa.py` | mutant `np.maximum(..., 0)` -> `-1` survives | add a test of `state(np.array([-500.0]))`: T = 288.15 + 0.0065*500 = 291.4 K, p > p0. |
| T-2 | test gap | `tests/unit/metrics/test_impact.py` | mutant `hypot(x, y)` survives | add a run launched from x != 0 (e.g. x0 = 100) and check `ground_range` is measured from the launch point. |

Other judgement notes: ISA above 84.852 km is isothermal 186.946 K by design (USSA-1976 continues 186.87 K to 91 km geometric, then rises; at 90 km geometric the code is +0.076 K, +2.4e-4 rho: fine for a rough extension). Impact speed at coarse sampling is a linear chord value (31.25 vs true ballistic value for the 3-sample example), inherent.

## Verdict

Passed with minor defects. Hand over to security / orchestrator; D-3 needs an orchestrator decision; T-1, T-2 are cheap test additions (QA may add them on request).
