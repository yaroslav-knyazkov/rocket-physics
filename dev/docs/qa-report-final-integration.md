# QA report: final integration of the vector point mass branch (HEAD 4602a2f)

## Кратко (RU)

- Вердикт: **ветку можно сливать в main**. Блокеров и major-дефектов нет; найдено 7 minor (QA-D1..D7) и несколько наблюдений.
- Полный прогон: 944 passed, 6 skipped (все 6 — эталонные данные OpenRocket-oracle ещё не поставлены, это не сбой), плюс 15 passed + 2 xfailed из моего нового файла `tests/unit/test_qa_final_integration.py`. ruff check и format чистые; mypy: 1 ошибка (`barrowman.py:96`, не тронут этой веткой, advisory); `test_model_docs` и `test_layering` зелёные.
- Независимый `solve_ivp` (без импорта библиотеки) с ISA, таблицей Cx(Mach), обратным квадратом g и четырьмя вариантами ветра совпал с публичным API: апогей до 0.06 м, посадка до 0.08 м, время посадки до 0.0005 с при шаге 0.01 с; при шаге 0.0025 с: 0.03 м / 0.02 м.
- Сравнение с main (штиль, постоянная атмосфера): разница не более 6e-7 м и 6e-7 с, кроме угла 89.9 градусов (4e-5 м, это сингулярность старой формулировки V/theta) и знака скорости при 90 градусах (в main V < 0 при спуске, теперь модуль). ISA в main не регистрируется, поэтому эффект «плотность по высоте» показан между двумя режимами этой ветки: +205 м апогея (+6.1%).
- Руководство по миграции, применённое к реальному файлу `fx27_pro54_flight.toml`, работает: файл конвертирован и считается, но в руководстве две неточности (правило `fins.station`, и нужно удалить старую строку `geometry = {...}`, иначе ошибка TOML). Сообщения об ошибках на исходном файле понятные.
- Потерянное покрытие удалённых тестов: прямые тесты hold-down и знака сопротивления на рельсе (`make_rail_rhs`) исчезли; я вернул их в своём файле (все зелёные). Покрытие вертикального спуска и фазы рельса на уровне полёта сохранено.
- LaTeX (сборка невозможна, проверено скриптом): скобки, окружения, ссылки, дубли меток, макросы в порядке; каждое уравнение блока «component build-up» сверено с кодом, расхождений по формулам, константам и знакам нет; найдены 3 неточности формулировок (QA-D6).

## Scope, method, environment

- Worktree `C:/Users/KNYAZKOVs/Desktop/yaro/rocket-physics-worktrees/vector-core`, HEAD 4602a2f. Python from `.venv/Scripts/python.exe`. Main (for the regression) imported read-only through `PYTHONPATH=<main>/src` in a separate process (checked via `rocket_physics.__file__`).
- Scratch scripts and logs: `C:/Users/KNYAZKOVs/AppData/Local/Temp/claude/s/641117862306/scratchpad/finalqa/` (`indep.py` independent integrator, `compare.py`, `regress.py`, `edge.py`, `probe*.py`, `texcheck.py`, `full.log`). Nothing under `cles-fx27` was touched (the example file was copied to scratch).
- One file added to the repo: `tests/unit/test_qa_final_integration.py` (15 pass, 2 `xfail(strict=True)` that pin QA-D1 and QA-D2).
- Verified facts are marked **[V]**; suspicion or judgment is marked **[S]**.

## 1. Test suites and static checks (item 7)

| Check | Result |
|---|---|
| `python -m pytest -rs -q` (full, default markers) | **944 passed, 6 skipped**, 331 s (before my new file) |
| My new file | 15 passed, 2 xfailed |
| `tests/test_model_docs.py` + `tests/test_layering.py` | 67 passed |
| `ruff check .` | All checks passed |
| `ruff format --check .` | 197 files already formatted |
| `mypy` (advisory) | 1 error: `src/rocket_physics/models/aerodynamics/barrowman.py:96: Unsupported operand types for / ("float" and "None")`. The file is not in the diff of this branch since 862f192 **[V]**: pre-existing |

The 6 skips are one reason: `tests/unit/models/aerodynamics/test_openrocket_crosscheck.py:134`, `v1d/v2d/v3d/v1l/v2l/v3l.json: oracle numbers not supplied yet (oracle='matlab-openrocket-block', empty arrays)`. The OpenRocket build-up is therefore **still not checked against any reference numbers** (risk R1 below). Default `addopts` excludes `perf`, `crosscheck`, `validation` markers, but no test in the tree carries them and the directories `tests/perf`, `tests/validation`, `tests/crosscheck_v1` do not exist **[V]**.

## 2. EF-5: the vector point mass replaces the old model (item 1)

**[V] Runs through the public API.** `api.run_simulation("flight", dict)` on the converted FX27 file gives apogee 3548.48 m (3388.48 AGL), rail exit speed 58.2506 m/s, landing 54.215 s at N -769.76, E 825.47 m (the number in the notes).

**[V] Old model removed.** `rhs_point.py`, `rhs_planar.py`, `rhs_6dof.py`, `select.py`, `point_flight.py` are gone; no import of them anywhere in `src`, `tests`, `tools` (the full suite imports everything). No notebooks or examples exist in the tree. Stale textual references remain: see QA-D5.

**[V] Schema v2 and the v1 refusal.** `schema_version = 1` is refused with a hint: "change it to schema_version = 2 ... See dev/docs/scenario-migration-stage4.md". Versions 0, 3, -1 are refused (`ConfigError`).

**[V] `dynamics` other than `point`** gives `ModelError: dynamics='planar' is not implemented yet (planar is M2, 6dof is M3); only 'point' runs`.

**[V] New result fields.**
- `apogee_agl` and `metrics["apogee_agl"]` equal `apogee - elevation` (test + my run).
- `landings`: never lands (run ended at 20 s) gives `(None,)`; strict JSON (`allow_nan=False`) of that result works. Mixed members (one lands, one still climbing) give `(Landing, None)`; verified in my new test, together with the strict JSON round trip (`"landings": [{...}, null]`). Landing time/speed from linear interpolation between samples: error 2.5e-6 s at dt 0.01 s for a parabola, negligible. Three identical members through the scenario path give three identical landings.
- Note **[V]**: the "ground" of a member is the altitude of its **first sample** (`metrics/impact.py:_ground`). A member that starts airborne never "lands" relative to its own start. Documented in the module docstring; correct for scenario flights (always from the pad), but a trap for `run_flight` callers.

**[V] `rail_length`.** `inf`, `nan`, `0`, `-1` are refused through the scenario (`ConfigError` from pydantic `gt=0, allow_inf_nan=False`) and through `run_flight` (`ConfigError: rail_length must be finite and > 0`). `1e-9` and `1e9` run (a 1e9 m rail: the vehicle stays on the rail, rises, slides back and "lands" at the pad with east = 0, consistent).

**[V] `rail_exit_speed`.** On the FX27 case 58.2506 m/s, matching my independent integration (58.2576 at its own rail-exit step, difference 0.007 m/s from the 0.01 s grid; at dt 0.0025 s: 5e-5). Absent from the metrics when no member started on the rail; NaN per member that never was (tests exist).

**[V] On-rail axis.** On the 41 samples on the rail, `axis_elevation` equals 84 degrees to 4e-16 rad and `axis_azimuth` equals 133 degrees exactly; the first free sample has 83.998 degrees (smooth). Heading at rest is NaN (documented).

### Deleted tests: did coverage get lost?

Reviewed the deleted test names (`git show 862f192:<file>`) against the new ones:

| Deleted | Where it went | Verdict |
|---|---|---|
| `test_rail_phase.py` (12) and `test_point_flight.py` (16) | `test_flight.py` (25 tests): hold-down, never leaves pad, no slide back below the pad, release permanent, exit speed step-independent, airborne start, ensemble held/released, vertical descent closed form, scipy landing at 45/84/89/89.9/89.998/90 degrees, error shrinks with step | covered |
| `test_rail_rhs_holddown.py` (3 tests at RHS level) | no equivalent: only the flight-level observation (`position == 0` while held, mass burns) | **lost at RHS level**: held flag with `s_ddot <= 0`, "not held when force is positive or off the pad", drag sign when **sliding back** down the rail. I re-added these three in `tests/unit/test_qa_final_integration.py` (pass) |
| `test_rhs_point.py` (17) | gravity-turn equation tests have no counterpart by design; `v < v_eps` rules replaced by `direction()` zero below `REST_SPEED_EPS` tests; drag on descent / at rest by `test_vector_forces.py`; batch equals single kept | covered |
| `test_theta_stays_exactly_at_the_rail_value_while_on_the_rail` | scenario test checks the axis at t=0 only | partial; I checked all 41 rail samples by hand (above), exact |
| `test_without_rail_length_the_run_is_the_plain_m1_integration` | `test_flight.py:262-266` (`rail_length=None`) | covered |

Hold-down, rail phase and vertical descent are covered at flight level; the only real loss was the RHS-level trio, now restored.

## 3. EF-6 wind and independent integration (item 2)

### 3.1 Conventions and edge cases **[V]**

- Wind is the direction it blows FROM, clockwise from North; the air moves the opposite way: from 0 gives (N -5, E 0); from 90 gives (0, -5); from 180 gives (+5, 0); from 270 gives (0, +5). Tests in the new file; matches `eq:wind:from-direction` in the LaTeX.
- Table: linear in the N and E components; values below the first and above the last height are held; 350 to 10 degrees passes through North (-9.848 at the midpoint), not through South. Negative heights (a table starting below the pad) work.
- Height is **above the pad** (`-pos[2]`), not sea level: confirmed because my independent code (heights above the pad) agrees to 0.08 m with the site elevation at 160 m.
- Rejected through the scenario (`ConfigError`): NaN or inf in any of the three columns, nested lists, strings, booleans (these by `ModelSelection`, commit 8cb322b).
- Rejected at **run time** with a raw `pydantic.ValidationError` (not `ConfigError`, and `api.validate` accepts): unsorted or duplicate heights, unequal lengths, empty table, negative speed, scalar instead of list, missing or extra key, uniform with NaN, inf, negative speed, missing field. See QA-D3. A 1-row table works. `uniform` direction 720 works.
- Wind on the rail: the drag on the rail uses the full relative velocity and takes its component along the rail (`rail.py:60-69`); the crosswind therefore reduces nothing and adds nothing along the rail except through `|v_rel|`. Agrees with my independent code (rail exit speed 58.25720 vs lib 58.25 at the same grid).
- Documented model limit, not a defect **[S for severity]**: the axis snaps from the rail direction to the relative-wind direction at rail exit. With a 10 m/s exit speed (demo scenario) and 5 m/s crosswind the thrust direction turns by atan(5/10) = 26.6 degrees in one step. For wind comparable to the rail exit speed the result is not physical; no warning is raised.

### 3.2 Independent integration (scipy `solve_ivp`, DOP853, rtol 1e-11, imports nothing from the library)

Physics in `indep.py`: NED, ISA (troposphere/lower stratosphere formulas, geopotential reading as the library default), inverse-square g (R_E 6378137 m, flat-earth direction), tabulated Cx(Mach) (`mach=[0,.3,.8,1,1.2,2,4]`, `cx=[.45,.45,.55,.9,.8,.6,.5]`), thrust table of the FX27 motor, linear burn, held on the pad until lift-off found by root finding, rail to 12 m (84 degrees, azimuth 133), then free flight with axis along the relative velocity, events for rail exit and for the pad crossing. Public API scenario: user's FX27 geometry file with `isa`, `inverse-square`, `tabulated`.

Reference values (independent) and the library's difference at each step size (library minus reference):

| Case | ref apogee AGL (m) | ref landing t (s) / N / E (m) / V (m/s) |
|---|---|---|
| calm | 3356.2622 | 53.7559 / -814.545 / 873.492 / 191.416 |
| crosswind 5 m/s from 43 | 3329.3295 | 53.5319 / -291.144 / 1341.319 / 190.933 |
| headwind 8 m/s from 133 | 3191.3842 | 52.3672 / -1468.844 / 1575.143 / 188.652 |
| tailwind 6 m/s from 313 | 3397.2798 | 54.0945 / -232.779 / 249.625 / 191.945 |
| table (0 m 2 m/s from 133; 300 m 7/150; 1200 m 12/190; 2500 m 5/350) | 3304.7323 | 53.3368 / -1134.492 / 1183.818 / 190.539 |

| dt (s) | d apogee (m), 5 cases | d landing t (s) | d N / d E (m), worst | d V (m/s) | CPU per 120 s flight |
|---|---|---|---|---|---|
| 0.02 | +1.07 .. +1.14 | +0.0079 .. +0.0083 | 0.47 / 0.51 | +0.026 | 5-6 s |
| 0.01 | +0.053 .. +0.059 | +0.0004 .. +0.0005 | 0.076 / 0.081 | +0.006 | 10-13 s |
| 0.005 | +0.135 .. +0.144 | +0.0010 .. +0.0011 | 0.071 / 0.076 | +0.005 | 23-25 s |
| 0.0025 | +0.026 .. +0.028 | +0.0002 | 0.022 / 0.024 | +0.002 | 45-49 s |

Reading: the vector model with a ISA, Mach table, wind and the rail phase agrees with an independent integration to 1e-5 relative in apogee and 0.1 m in landing at the default step 0.01 s, and converges to 0.03 m / 0.02 m at 0.0025 s. All five wind cases behave the same, so the wind adds no discretisation error of its own. Time to land: calm 53.756 s against 53.757 at dt 0.0025.

Observation **[S]**: the apogee error is **not monotone** in dt (0.0585 at 0.01, 0.142 at 0.005, 0.027 at 0.0025). My guess is the step-function mass flow (`LinearBurnMass`: `t <= burn_time`) evaluated at RK4 stages near t = 3.3 s combined with grid alignment (660 * 0.005 = 3.3000000000000003); a mass error of order mdot * dt / 6 = 4e-4 kg gives about 0.15 m. The size (4e-5 relative) is harmless; I did not prove the cause.

Both models share the stated modelling assumptions (axis along the relative velocity, rail drag by projection), so this confirms implementation, ISA/Mach wiring, the wind sign and the height reference, not the assumptions themselves.

## 4. Regression against main (item 3)

Same physical scenario, calm air, constant density 1.2063 kg/m3, constant g = 9.80665, linearized `c_x0 = 0.5`, original `fx27_pro54_flight.toml` on main (schema 1) against the converted one on this branch (all numbers in metres, seconds, m/s):

| Rail elevation | d landing t | d landing N / E | d apogee | d rail exit speed | d landing speed |
|---|---|---|---|---|---|
| 84 | 1.8e-10 | 2.0e-7 / 2.2e-7 | 2.2e-8 | 1e-13 | 2e-10 |
| 45 | 6.8e-9 | 1.5e-7 / 1.6e-7 | 6.1e-7 | 6e-14 | 9e-9 |
| 89.9 | 5.6e-7 | 3.9e-5 / 4.2e-5 | 8.2e-7 | 2e-14 | 2e-9 |
| 90 | 2e-14 | 1.3e-20 / 1.4e-20 | 4.5e-13 | 7e-15 | 373.4 (see below) |

Explained differences:
- 89.9 degrees: 4e-5 m and 5.6e-7 s. The old formulation (V, theta) has a singular term at theta near 90 degrees; the notes quote the same order (old error 0.015 s / 0.8 m at 89.998 against scipy). Not a defect of the new model.
- 90 degrees: landing speed main **-186.688** against branch **+186.688**. In main the accessor `speed` is the signed V (negative in a vertical descent after the vertical-descent fix); the vector model's `speed` is the norm, always >= 0. The magnitudes agree to 2e-9. **A behaviour change** to mention in the release note (the notes document the accessors, not this sign).
- The "intended density-at-altitude change" cannot be observed against main: main registers only the `constant` atmosphere (`no model registered for atmosphere.'isa'`), so main never did density at altitude from a scenario. On this branch, the same scenario with `isa` instead of the constant 1.2063 (ISA density at 160 m is exactly 1.2063) gives: apogee AGL 3388.48 to 3593.66 m (+205.2 m, +6.1%), landing 54.215 to 55.774 s (+1.56 s), landing (N -769.76, E 825.47) to (-858.33, 920.44), landing speed 186.28 to 194.11 m/s. With inverse-square gravity on top: apogee 3595.18 m (+1.5 m), landing 55.812 s. Density falls from 1.206 to about 0.9 kg/m3 at 3.5 km, which accounts for less drag over the climb; the independent integration of section 3 reproduces the ISA numbers.

## 5. Commit 8cb322b, the stage 4 fix round (item 4)

| Fix (message) | Checked | Result |
|---|---|---|
| Robust Mach check | constant atmosphere with a flat table runs; Mach-dependent table raises `ModelError: ...depends on Mach number...choose an atmosphere that does (e.g. 'isa')`; length mismatch and empty table raise `ModelError: could not evaluate the aerodynamics model to check whether it needs Mach number (ValueError: ...)` | works for ordinary tables; **the probe has holes: QA-D2** |
| Strict list params | NaN, inf, `True`, `"0"`, nested list in a list param: `ConfigError`; ints in lists accepted | works |
| Helpful errors | original FX27 file: 5 errors plus a "How to fix" block naming the unit and the nose-tip reference, and the v1 hint | works, readable |
| Migration note | followed literally (section 6) | works with two inaccuracies (QA-D4) |

Unsorted `mach` in `tabulated` is accepted and used silently (`np.interp` needs ascending x; the module says "unchecked"): with `mach=[2,1,0]` the flight runs on garbage drag. Pre-existing and documented in `tabulated.py`; listed for completeness (O3).

## 6. Migration guide applied to the user's file (item 6)

Copy: `finalqa/fx27_orig.toml`; result `finalqa/fx27_v2.toml`. Steps and where the guide helped or not:

1. Ran the original file: validation fails with 5 errors; the "How to fix" block lists the missing `geometry.nose`, `forward_tube`, `fins`, `motor.propellant_station` with units and the nose-tip reference. The v1 error gives the exact edit. Helpful. One nit: the pydantic text for each missing table shows `input_value={'nose_length': 0.5, ...}` (it is clear enough).
2. `schema_version = 1` changed to 2 (as the error and the guide say).
3. Geometry **invented** (the file has none; its comment says PLACEHOLDER): nose 0.5 m ogive, base 0.08 m; forward tube 1.5 m, diameter 0.08 m (so length 2.0 as in the file, diameter = the file's `reference_diameter`); four square fins, root 0.2, tip 0.08, semispan 0.09, sweep 0.1, thickness 0.003, station 1.75; `propellant_station = 1.7`. These are not the real rocket's values.
4. Kept `linearized` aero and `constant` atmosphere. **It runs**: apogee 3548.48 m, rail exit 58.25 m/s, landing 54.215 s (identical to main to 1e-7).

Where the guide failed:
- **The old line `geometry = { nose_length = 0.5, ... }` must be deleted.** The guide says the old keys "are no longer used", not "delete the line". Leaving it and adding `[rocket.geometry.nose]` is a TOML error before the library sees the file: `TOMLDecodeError: Cannot declare ('rocket', 'geometry', 'nose') twice`. **[V]**
- **The rule for `fins.station` is wrong in the guide**: "`0 <= station <= total_length`". Real rule: `station + root_chord <= total_length` (station 1.9 with root 0.2: "fins.station + fins.root_chord = 2.1 exceeds total_length=2.0"). **[V]**
- The guide says the geometry is "read by the drag build-up", but with `linearized` or `tabulated` aero nothing reads it except the consistency checks; a migrating user would like to be told that placeholder geometry is acceptable there.
- The guide does not mention the new options now available (ISA, inverse-square, uniform and profile wind) or the stale comment in the user's file "the only atmosphere that flight supports today" (no longer true).

## 7. LaTeX component build-up (item 5)

### 7.1 Script checks (`texcheck.py`, every `.tex` file under `dev/docs/latex`, comments stripped) **[V]**

Brace balance: no unbalanced file. `\begin/\end`: all matched. Duplicate labels: none. Undefined `\ref/\eqref`: none (all `\S\ref{model:...}` resolve). Macros: only `\todo, \simtodo, \restodo, \notsim, \figtodo, \comptodo, \reservedfamily, \nomgroup, \ai` are custom and all defined in `preamble.tex`; every other command is standard LaTeX/amsmath/bm/nomencl/xcolor, and main.tex loads `amsmath, bm, nomencl, xcolor, tikz`. No `\cite` and no `.bib`. 32 equation labels are not cited by `\ref` (information only). Every `Implements:` label in `src` (49 distinct) exists in the tex.

### 7.2 Equation-by-equation against the code **[V]**

Matches (formula, constants, switches, signs): `eq:aero:reference-area` (`config/geometry.py`: max body diameter, pi/4 d^2); `eq:aero:area-conversion` (each term at its own area, in `buildup.py`/`transitions.py`/`fins_drag.py`/`parasitic.py`); `eq:aero:cx0-buildup` (seven terms, `DragBreakdown.total`); `eq:aero:skin-friction` (1.48e-2 below Re 1e4, (1.5 ln Re - 5.6)^-2, R_crit = 51 (Rs/L)^-1.039, 0.032 (Rs/L)^0.2); `-mach` (1 - 0.1 Ma^2; /(1+0.15 Ma^2)^0.58; /(1+0.18 Ma^2); floor rule; hard switch at Ma = 1); `-area` ((1 + 1/(2 f_B)) A_wet,b + (1 + 2 t/c_bar) A_wet,f, f_B = L/d_ref, A_wet,f both sides = n (cr+ct) s); `eq:aero:stagnation-cd` (1 + Ma^2/4 + Ma^4/40; 1.84 - 0.76/Ma^2 + 0.166/Ma^4 + 0.035/Ma^6; factor 0.85; the 0.5% jump at Ma = 1 is real: 1.275 against 1.281); `nose-joint` (0.8 sin^2); `nose-pressure` (tan eps = 1/(2 f_N); k1 = 4/(gamma+1)(1 - 0.5 sin eps); bridge 1 to 1.3; closed form 2.1 sin^2 + 0.5 sin/sqrt(Ma^2-1); the a, b fit through value and slope at Ma 0.8 as in `_conical_pressure_cd`); `nose-ogive` (0.72 (k - 0.5)^2 + 0.82, only for ogives); `nose-stoney` (C0 (C3/C0)^log4(fN+1); zero below the first table Mach, held above); `transition-shoulder` and `-boattail` (f_s = L/(d2 - d1), xi = 1 | (3 - f)/2 | 0 at f = 1, 3; area ring pi/4 (d1^2 - d2^2)); `base-drag` (0.12 + 0.13 Ma^2; 0.25/Ma; minus exit area only while burning); `base-step`; `fin-leading` (three branches of 3.89, 0.9 and 1.0 limits, 1.214/0.502/0.1095); `fin-pressure` (cos^2 of the leading-edge sweep, TE = base | 1/2 base | 0, frontal area n t s); `parasitic` (max(1.3 - 0.3 l/d, 1) C_stag; A_par with max(1 - l/d, 0)); `cna-component` (2[A(l) - A(0)]/S_ref, nose 2 (d_n/d_ref)^2); `cp-component` (station + (l A(l) - V)/(A(l) - A(0)), frustum volume); `fin-cna` (4 n (s/d)^2 / (1 + sqrt(1 + (2 beta l_m/(cr+ct))^2)) times k_ff K_T; code form `2 pi s^2/A_ref / (1 + sqrt(1 + (beta s^2/(A_fin cos Gamma_c))^2))` times n/2 is algebraically equal, with l_m = s/cos Gamma_c; k_ff table 1, .948, .913, .854, .810, .750; K_T = 1 + r_f/(s_f + r_f)); `fin-cp` (x_sw/3 (cr+2ct)/(cr+ct) + 1/6 (cr^2 + ct^2 + cr ct)/(cr+ct)). Viscosity: Sutherland formula and constants (1.716e-5, 273.15, 110.4) equal in tex, appendix table and `constants.py`.

Validity ranges: the tex statement that fins and lift refuse Ma > 1 matches `normal_force.py` (`ModelError` above 1.0); the supersonic shoulder warning flag exists (`transitions.py`); turbulent only; one Reynolds altitude (`FlowReference`).

Status texts: the `\notsim{...coded as a function that builds the table; a run reads the table...}` is true: `drag_buildup` is called only by `tables.py` (no registry entry runs it). Wind: `\notsim{not coded}` for the power law is true (no such model); the profile text "a table typed into the scenario is coded; reading a balloon sounding or a forecast is not" is true (`profile` takes the three lists; no loader). Atmosphere speed-of-sound `\notsim` ("measured profile not selectable by a run", "constant atmosphere has no speed of sound") matches the registry.

`Implements:` pointing to the right code: checked for all `eq:aero:*`, `eq:wind:*`, `eq:atmosphere:viscosity`, `eq:flight:newton`, `eq:flight:m1-vector`, `eq:rail:*`: each label sits in the module that computes that equation. `eq:aero:area-conversion` is attached to `buildup.py` while the multiplications are spread over the term modules (acceptable, noted).

### 7.3 Findings

See QA-D6 (wording) and R1 (no oracle).

## 8. Defects

No blocker, no major.

| ID | Severity | Where | What |
|---|---|---|---|
| QA-D1 | minor | `src/rocket_physics/models/wind/profile.py:17-35` | `ProfileWindConfig` accepts NaN and inf in every column when built directly (`np.diff([0, nan]) <= 0` is False; `min(...)` ignores a NaN). Through the scenario the new strict list validator (`config/selection.py`) refuses them, so only direct use (a plugin, `register_model`) is exposed. Repro: `ProfileWind(ProfileWindConfig(heights_m=[0.0, float("nan")], speeds_m_s=[1.0, 2.0], directions_from_deg=[0.0, 0.0])).velocity(np.array(0.5), np.array(0.0))` returns `[nan, -0, 0]`. Expected: `ValueError`, as `UniformWindConfig` does (`allow_inf_nan=False`). Pinned by the xfail test `test_the_profile_wind_config_refuses_nan_and_inf_itself`. |
| QA-D2 | minor | `src/rocket_physics/simulations/scenario_models.py:131-156` (`_PROBE_MACH_NUMBERS = (0.3, 0.9, 1.1, 2.0)`) | The "does the drag depend on Mach" probe samples four points. A table that varies only between them passes, and the flight then silently uses the drag at Mach 0. Repro (constant atmosphere): `aero = tabulated, mach=[0,0.3,0.9,0.95,1.05,1.1,4], cx=[.5,.5,.5,.9,.9,.5,.5]` runs with no error (apogee AGL 3385.67, the same as a flat table; the bump is ignored). Also `mach=[0,.1,.3,4], cx=[.9,.5,.5,.5]` flies at Cx 0.9 everywhere: apogee 2563.97 against 3385.67 for the flat 0.5 table. Expected: `ModelError` as for a table that differs at the probe points. Suggested: probe the table's own grid, or a dense Mach range. Pinned by an xfail test. |
| QA-D3 | minor | `simulations/scenario_models.py:_build` (`config_model(**params)`), `api.py:validate` | Model parameter errors (wind table unsorted, unequal lengths, empty, negative speed, missing key; uniform wind with a missing field) are not seen by `api.validate` and surface during the run as a raw `pydantic.ValidationError`, not the documented `ConfigError`. Pre-existing pattern for all model families, but wind makes it user-visible. |
| QA-D4 | minor | `dev/docs/scenario-migration-stage4.md` (Consistency rules, What to add) | (a) `fins.station` rule is wrong: real rule is `station + root_chord <= total_length`. (b) it never says that the old inline `geometry = {...}` line must be deleted (TOML error otherwise). (c) says the build-up reads the geometry; with `linearized`/`tabulated` aero it is only consistency-checked. |
| QA-D5 | minor | stale references to deleted modules | `src/rocket_physics/dynamics/attitude.py:25` ("wiring it into `rhs_planar.py`/`rhs_6dof.py`, which stay the unconditional-raise stubs they are today": the files no longer exist); `tests/unit/numerics/test_rk4.py:71` (comment about `dynamics/rhs_point.py`); `dev/docs/latex/rewrite-pending.md:130,177,179` (cite `rhs_point.py`). Historical `architecture-stage*.md` are not counted. |
| QA-D6 | minor | `dev/docs/latex/models/aerodynamics.tex` | (a) Limits list, "Transonic drag of the nose": "the other nose shapes rely on measured tables, and only on those": not exact, the `power` family at n = 0 uses the stagnation curve and at n = 1 the conical route, `parabolic` at k = 0 the conical route (blends in `nose_wave.py`). (b) the text says base drag is a function of Mach and the burning switch, but a flight reads one Mach-only table (`TabulatedAero`), so a run cannot switch between a burning and a coasting base drag; not stated (the `\notsim` says only "a run reads the table"). (c) `A_wet,b` is described as "the wetted area of the body" but the code uses a cone closed form for the nose of any shape (`config/geometry.py:wetted_area_body`, documented there as an approximation). Also naming: `geometry.mean_aerodynamic_chord` is the mean chord (cr + ct)/2, which agrees with the tex "c_bar" but not with the usual meaning of MAC. |
| QA-D7 | minor | `models/protocols.py:123`, `simulations/scenario_models.py:86-88` | `WindModel.velocity(altitude, t)`: the argument is called `altitude` but receives the height above the pad (the docstring says so). A user wind model that reads it as height above sea level is silently wrong. A model that keeps the old contract (returns a speed-like `(N,)`) is not rejected up front: the loop broadcasts `(N,3)` against `(N,)` silently and the run dies only after the whole integration in `_axis_angles` with `ValueError: operands could not be broadcast together with shapes (1,2401,3) (1,2401)`. Repro: `finalqa/probe4.py`. Suggested: rename the parameter to `height`, check the returned shape once. |

## 9. Observations and risks (not defects)

- **R1 [V]:** the OpenRocket build-up (6 vehicles) has never been compared to oracle numbers (6 skips). Formula-to-tex agreement is good (section 7), but a transcription error in the Stoney tables or in the fitted nose constants would not be caught. The tex itself carries `\restodo` for this.
- **O1 [V]:** the speed accessor changed sign convention in vertical descent (section 4).
- **O2 [S]:** instant axis turn at rail exit in wind comparable to the exit speed (section 3.1). No warning.
- **O3 [V, pre-existing]:** `tabulated` accepts unsorted `mach` silently.
- **O4 [V]:** `metrics["apogee"]`/`apogee_time` of a run cut before apogee report the last sample (e.g. `apogee_time = 20.0`) with no flag; `landings` is `None`. Only reachable with a short `flight_duration_s`.
- **O5 [V]:** CPU time: 10-13 s for a 120 s flight at 0.01 s while another full suite was running (notes quote 5.5-8 s); 45-49 s at 0.0025 s.
- **O6 [V]:** `Landing.time` and position use linear interpolation between samples; fine at 0.01 s (2.5e-6 s), would matter at coarse steps.
- Uniform wind of 1e6 m/s is accepted and ends in NaN with a `RuntimeWarning` (no upper bound on speed): input is absurd, noted only.

## 10. Files

- Report: `dev/docs/qa-report-final-integration.md`
- New tests: `tests/unit/test_qa_final_integration.py` (15 pass, 2 strict xfail)
- Scratch: `C:/Users/KNYAZKOVs/AppData/Local/Temp/claude/s/641117862306/scratchpad/finalqa/` (`full.log`, `indep.py`, `compare.py`, `compare.out`, `regress.py`, `reg_main.json`, `reg_branch.json`, `edge.py`, `probe2-6.py`, `texcheck.py`, `fx27_orig.toml`, `fx27_v2.toml`)
