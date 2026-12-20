## Кратко (RU)

- Вердикт: годно с замечаниями; блокеров нет. Полный прогон: 1093 passed, 6 skipped, 2 xfailed (D6, D7); ruff и ruff format чисты; mypy - только известная ошибка barrowman.py:96; test_model_docs.py зелёный.
- Запуски без Монте-Карло побитово совпадают с cb5d8fc (2 сценария). Статистика, эллипс, воспроизводимость (1 и 2 процесса, 5 и 10 выборок, пересборка выборки k) и распределения сходятся с независимым расчётом numpy.
- Главная претензия (major C1): строка "Max acceleration" (17.7 g) зависит от шага интегрирования: 12 g при шаге 0.1, 17.7 при 0.05, 21 при 0.025, 29 при 0.0125, 32 при 0.00625 (предел около 36 g: мгновенное раскрытие основного купола). Читателя вводит в заблуждение; то же для "Max drag of the canopies".
- Мелочи: "-0.0" в таблицах, курс 0 для посадки в точку старта, "Landings n/a" при 1-2 посадках, RuntimeWarning при одной выборке, длинный текст причины отказа ломает ширину таблицы, не севшие за 120 с полёты молчат.
- Физика демо верна: посадка к западу от площадки при западном ветре следует из модели (тяга по относительной скорости); бюджет сноса сходится.
- Скорость: один полёт 3.1-3.7 с (не 5 с); ISA около 35 % времени; самое дешёвое: считать ISA один раз за вычисление силы (-20 %), не считать силу куполов пока они закрыты (-5 %), не интерполировать нулевую компоненту ветра (-3-5 %); все варианты побитово совпадают.
- Окружение: два простаивающих процесса `python con.py` (PID 2944, 23316) остались; taskkill был отклонён классификатором, не повторял.

## Method

Independent numpy/hand calculations in a scratch dir (not the developer's tests). Interpreter: shared venv with `PYTHONPATH=<worktree>/src`. State before the work: cb5d8fc (extracted with `git archive`).

## 1. Runs without Monte Carlo vs cb5d8fc: PASS

Two scenarios (examples/demo_rocket.toml without `dispersion`, tests/data/demo_rocket.toml), old tree vs new tree: `t`, `y` (all states), `metrics`, landings and events are bitwise equal (`np.array_equal`, equal sample counts 1965 and 794). The only intended difference is `config_echo` now holding the scenario and the extra `aux["chute_cd_area"]`.

## 2. Statistics: PASS (2 minor findings)

Against own numpy: mean, std (ddof=1), standard error std/sqrt(n), 5/50/95 % percentiles (`np.percentile`, linear), min/max for n = 2, 3, 5, 40, with NaN and inf mixed in, n = 1 (std and std_error NaN, no crash), all NaN (count 0, everything NaN), empty array. All equal to 1e-12 relative. Ellipse: semi-axes and bearing equal to a closed-form 2x2 covariance solution for n = 3, 4, 30; bearing convention checked on N-S line = 0, E-W = 90, NE diagonal = 45, NW-SE = 135; fewer than 3 finite landings gives `None`; collinear points give semi-minor 0. `fraction_below` = mean(x <= limit), sqrt(p(1-p)/n).
- minor: a degenerate scatter (all points equal, or a circle) prints a bearing (90 deg) that means nothing; and `fraction_below` gives standard error 0 at p = 0 or 1.
- minor: `std_error` is `np.float64`, `std` a `float` (type mixing only).

## 3. Reproducibility: PASS

Demo scenario (step 0.2 s for speed): same seed, 1 vs 2 workers, 10 samples: all 9 metrics and all 8 drawn inputs bitwise equal. 5 samples equal the first 5 of 10 (metrics and inputs). Samples 0, 3, 7 rebuilt with `api.monte_carlo_sample`, flown with `run_simulation` and measured with `flight_history`: every metric `==` the study value. Per-sample `scenario.seed` all different (10 distinct values). Input scenario dict unchanged after a study (`==` a deep copy).

## 4. Distributions, errors, failed samples

- PASS: 400 000 draws: normal(5, 0.3) gives mean 5.0006, std 0.3003; uniform(2, 6) gives 3.9995, 1.1559 (theory 4, 1.1547), range inside [2, 6]; scale_normal(0.1) factor 1.00003, 0.09999. A list is scaled as a whole by one factor, the nominal dict is not touched.
- PASS: 22 bad configurations each raise `ConfigError` with a message naming path and reason and with zero flights started (counted by wrapping `run_flight_from_scenario`): unknown key, key under a number, list index out of range / not a digit, string target, dict target, empty / double-dot path, tied fields (burn_time, thrust_curve.t, reference_area, geometry.*, seed), list with `normal`, negative sigma, low >= high, wrong parameter count, NaN parameter, unknown distribution, two distributions. samples 0 / -1, workers 0, no fields: `ConfigError`.
- PASS: failed samples are reported and counted: negative `dry_mass`, negative canopy factor give `ValidationError` text per sample (5 of 8 failed, identical with 1 and 2 workers); `samples`=8, `succeeded`=3, metrics NaN at failed indices, statistics count 3, inputs keep all 8 drawn values. All failed: statistics count 0 and every cell `n/a`, no crash.
- Finding (minor, M1): failure reason is the raw pydantic text (about 200 characters, with a URL), truncated at 300 characters; in the console it widens the whole table to 250+ columns.
- Finding (minor, M2): a sample that flies but does not land inside the 120 s cap is not a failure and not marked; the study shows "Flown 3, Failed 0" but landing N = 0, with no sentence telling why (observed with light dry_mass draws). The reader may take it for a bug.
- Finding (minor, M3): a study with 1 or 2 landings prints "Landings n/a" in the landing section (the ellipse needs 3); the true count is not shown.
- Finding (minor, M4): one-sample study: the inputs table calls `np.std(..., ddof=1)` and numpy emits `RuntimeWarning: Degrees of freedom <= 0` twice (printed to stderr; an error under `-W error`). Test: `tests/unit/test_qa_monte_carlo.py::test_one_sample_inputs_table_emits_no_warning` (strict xfail).

## 5. flight_history: PASS

Demo flight, step 0.05 s, 1965 samples; own formulas: ISA (USSA-1976 troposphere, same constants as the package), wind from the profile with North/East components interpolated linearly in height (as the wind model documents), `Cd(M)` from the table by `np.interp`, `q = rho V^2 / 2`, `D = q S Cd`, thrust from the table, mass `m0 - propellant * min(t, tb)/tb`, canopy drag `0.5 rho (Cd S) V^2`. Whole flight: altitude exact, air speed and Mach relative difference 3e-16, Cd 2e-16, q and drag 1.7e-7 relative, thrust exact, canopy drag at t = 25, 30, 50, 75, 95 s equal to 6 digits (e.g. 58.4611 vs 58.4612 N). Consistency `m a = sum F`: the force model rebuilt from the history (thrust and drag along the relative-velocity direction, canopy drag, weight) against the central-difference acceleration: median error 1.8e-6 m/s^2 over the flight; the only differences are the first sample (rail start) and the canopy opening instant (the force jumps). `history.acceleration` equals `norm(np.gradient(v))` to 1e-14.
- Pre-existing, not this work (flight is bitwise equal to cb5d8fc): the mass after burnout is 7.9967 kg instead of 8.0 (0.0033 kg lost to the RK4 stages that straddle burn-out); the history reports what the flight used.

## 6. Console

Full print of the demo flight (step 0.1 s) and of variants: no parachute, vertical rail with zero wind (with and without parachute), constant atmosphere (no speed of sound), one canopy at apogee that does not land inside 120 s, thrust x6. All text encodes to cp1252; all `data_*` values are finite (NaN only where the print says `n/a`).
- PASS: values and units against hand calculation: total impulse 2586 N s (trapezoid), average thrust 808.1 N, Isp 206.0 s (= 2586 / (1.28 g0)), T/W 11.43 = 1040/(9.28 g0), height at burnout equals the event row, bearing 257 deg = atan2(East -476.2, North -112.3) clockwise from North (compass convention right: West-South-West), apogee above sea level = pad 700 m + 1968 m.
- PASS: every row and every table cell of the printed text equals its `data_*` value formatted with the row format (0 mismatches over all 7 flight sections); data values equal `result.landings[0]` and `result.apogee_agl[0]` exactly.
- PASS: no speed of sound: Mach `n/a` in rows and tables, max-Mach lines dropped from the aero table, no crash. No parachute: canopy drag 0.0, "Parachutes 0". Flight that does not land: summary landing rows and landing section `n/a`, no crash. Vertical rail + zero wind: landing at exactly 0.0 / 0.0.
- C1 (major, misleading number): **"Max acceleration" is a property of the time step, not of the flight.** Same demo, step 0.1 / 0.05 / 0.025 / 0.0125 / 0.00625 s: 12.0 g (peak then at lift-off) / 17.7 / 21.0 / 29.2 / 32.3 g, still rising towards about 36 g. Cause: the model opens the main canopy instantly (C_D S jumps 0.09 -> 3.52 m^2 at about 40 m/s); the force just after opening is (3.0 kN - weight)/8 kg, about 36 g; the stored samples are 0.05 s apart while the speed collapses in 0.05-0.2 s, so the central difference sees only a fraction. Hand check: the force model rebuilt from the history gives 19.8 g at the first sample after opening. A reader sees "17.7 g", cannot tell it is an artefact, and gets another number on another step. Same cause: "Max drag of the canopies" (1655 N at step 0.1; about 2.9 kN instantaneous). Suggested fix (developer): exclude or label the opening transient, or compute from forces and say "includes canopy opening shock". The flight itself is converged: landing moves 0.3 m between step 0.1 and 0.00625.
- C2 (minor): `-0.0` printed: the height at "ground impact" is -1.4e-5 m, printed `-0.0` in the trajectory and aero tables (every landing flight); any small negative statistic prints `-0.0` in the Monte Carlo tables. Test: `test_no_negative_zero_in_the_console_text` (strict xfail).
- C3 (minor): landing on the pad (vertical rail, zero wind) prints "Bearing 0 deg"; the bearing of a zero distance is undefined, should be `n/a`. Same for a degenerate Monte Carlo ellipse.
- C4 (minor): the two parachute events are both labelled "parachute open" (drogue and main indistinguishable).

## 7. Physics of the demo: landing West of the pad with wind from the West is CORRECT for this model

Model: point mass, `m dv/dt = (T - D - D_c) v_hat_rel + m g`; thrust and drag along the unit velocity relative to the air (zero angle of attack at every instant). Wind from 270 deg blows towards East: (North, East) = (-s cos 270, -s sin 270) = (0, +3 m/s) at the pad.
1. The rail points to 270 deg at 85 deg elevation: at rail exit the ground velocity is tilted 6.8 deg West, but v - w has an East component -2.3 - 3.0, so the relative tilt is 11.7 deg (computed from the trajectory).
2. Thrust follows v_rel; with no restoring or lateral force in the model the direction in the air frame is carried along (dv_E/dt = a (v_E - w_E)/V_z with V_z = a t gives v_E - w_E growing linearly with t): the path stays tilted. At burnout: tilt 14.4 deg, horizontal speed 58.6 m/s West, 106 m downrange; 16 s of coasting at 30-58 m/s gives apogee 736.9 m West (table: 736.2). A real stable rocket also weathercocks into the wind, so the sign is right; the size is that of a model with perfect and instant weathercocking.
3. Descent: drift equals the wind integral minus the lag. North: displacement -113.8 m against wind integral -119.7 m (5 % lag). East: +260.7 m against +469.6 m; the deficit 209 m is the horizontal momentum the canopy must kill: 1 s delay x 30.9 m/s = 31 m, plus drogue decay u0/k with k = rho C_D S V/(2 m) = 0.236 1/s and u0 = 40 m/s, 170 m; total 201 m (observed 209 m). Net landing 476 m West, 112 m South (wind from 270-300 deg blows partly southward).
Verdict: sign and size follow from the equations. The 736 m upwind arc is a model property (perfect weathercocking of a point mass), made larger by the rail pointing into the wind (11.7 deg initial relative tilt); say so if the demo is shown as a real-rocket prediction.

## 8. Speed

Another agent's pytest ran intermittently, so timings are the minimum of 3-5 repeats and noisy by about 20 %. One demo flight (step 0.05 s, 1965 samples, 2132 RK4 steps, 8528 force evaluations): 3.1-3.7 s (not 5 s). `flight_history` 2 ms (not a cost). Monte Carlo, 10 flights at step 0.2 s: 17.7 s on 1 worker, 15.0 s on 2 workers (includes pool start-up).
cProfile (5.0 s under the profiler): `Isa.state` 18 400 calls, 1.73 s cumulative (35 %), about 49 microseconds of numpy-call overhead per call (8-layer loop, 161 000 `.any()` calls); called 2.2 times per force evaluation: once for body drag (`BodyAero.flow`) and once for canopy density (`air_density`, also while all canopies are closed). `ProfileWind.velocity` 11 812 calls, 0.53 s (10 %): 3 `np.interp` plus `np.stack`, the Down column is all zeros. `Surroundings.at` is called 3 283 times beyond the force evaluations (0.275 s, 5 %).
Cheapest changes that keep the result bitwise (each prototyped by monkey-patching in a scratch script, not in the tree; `np.array_equal` of the whole trajectory True for each and for all three):
1. Evaluate the atmosphere once per force evaluation (one-slot memo in `Isa.state`, or `BodyAero.flow` hands its density to the canopy term): CPU 3.28 -> 2.53 s (-20 to -25 %).
2. Skip the canopy drag term while `chute_cd_area` is all zero (first 20 % of the flight, and every flight with no canopy open): about -5 % (inside the timing noise).
3. In `ProfileWind.velocity` do not interpolate a Down column that is all zeros: about -3 to -5 % (inside the noise).
All three: roughly -25 to -30 %. A first guess, a single-layer fast path in `Isa.state`, was measured and did NOT help (3.14 -> 3.36 s): the cost is the number of numpy calls on tiny arrays, not the layer loop. Bigger wins need fewer force evaluations or a scalar path for N = 1 (out of scope).

## Gates

- Full `pytest` (default markers): 1093 passed, 6 skipped, 2 xfailed (D6, D7), 545 s; includes `tests/test_model_docs.py`. No other pytest was running at the start (`tasklist`/`wmic` checked).
- `ruff check .`: passed. `ruff format --check .`: 222 files formatted. `mypy`: 1 error, the known `barrowman.py:96`.
- New `tests/unit/test_qa_monte_carlo.py`: 25 pass, 2 strict xfail (M4, C2): statistics, ellipse closed form and bearing convention, distribution moments (200 000 draws), 12 bad-path cases refused before any flight, scenario unmodified, sample seeds differ.

## Defect list

| ID | Severity | What | Reproduce | Expected / actual |
|---|---|---|---|---|
| C1 | major | "Max acceleration" and "Max drag of the canopies" depend on the time step (canopy opens instantly) | `FlightInfo(api.run_simulation("flight", demo)).data_summary()["max_acceleration"]` with `integration.max_step` 0.1, 0.05, 0.025, 0.0125 | one value, or a labelled one / 12.0, 17.7, 21.0, 29.2 g |
| C2 | minor | `-0.0` printed | any flight with a landing, trajectory table row "ground impact" | `0.0` / `-0.0` (height -1.4e-5 m) |
| C3 | minor | bearing 0 deg for a landing on the pad | demo with `rail_elevation = 90`, wind `zero` | `n/a` / `0 deg` |
| C4 | minor | two events both named "parachute open" | demo flight, events table | drogue / main distinguishable / identical |
| M1 | minor | failure reason is raw pydantic text (URL, 200+ chars) and widens the table | dispersion `rocket.dry_mass normal [1, 3]`, `MonteCarloInfo(r).info_failures()` | short reason / 250-column table |
| M2 | minor | flown-but-not-landed samples are silent | same study: Flown 3, Failed 0, landing N = 0 | a line "not landed within 120 s: n" / nothing |
| M3 | minor | "Landings n/a" for 1-2 landings | study with 2 samples, `info_landing()` | `2` / `n/a` |
| M4 | minor | numpy RuntimeWarning (ddof) for a 1-sample study | `run_monte_carlo(..., samples=1)` then `MonteCarloInfo(r).data_inputs()` | no warning / warning (strict xfail test) |
| P1 | info, pre-existing | mass after burn-out 7.9967 kg instead of 8.0 | `history.mass[-1]` | 8.0 / 7.9967 (RK4 stages straddle burn-out; flight identical to cb5d8fc) |

## Environment notes

- Two idle `python.exe con.py` processes (PIDs 2944, 23316) are left: a script named `con.py` is the Windows device CON, so Python waited on stdin. My `taskkill` of them was denied by the auto-mode classifier; I did not retry. The orchestrator or user should kill them. Do not name Windows scripts `con.py`.
- `uv` not used; tests ran with the shared stage4-aero venv and `PYTHONUTF8=1 PYTHONPATH=<worktree>/src`.

## Fixes (developer)

- C1: "Max acceleration" is now "Max acceleration before canopies" (samples before the first `parachute_open`, plus the one sample before it, whose central difference reads the next one); "Max drag of the canopies" is replaced by "Drag of the canopies at touch-down" (steady descent, about the weight). Same values within 5 % at steps 0.1 / 0.05 / 0.0125 (test).
- C2: `render._text` drops the sign of a result that rounds to zero ("-0.0" -> "0.0"; "-inf" kept).
- C3: bearing is `n/a` for a landing closer than 1e-6 m to the pad; a circular Monte Carlo ellipse has bearing NaN (`n/a`).
- C4: `Event` has an optional `canopy` (1, 2, ...), set in `march.py` by one argument; the tables say "parachute 1 open", "parachute 2 open". `to_dict` adds `canopy` only when set.
- M1: failure reason is `path: message` per invalid field (pydantic), no URL; capped at 100 characters.
- M2: summary has "Flown, but not landed" (`MonteCarloResult.not_landed`).
- M3: landing section shows the real landing count and "Ellipse: computed / needs 3+".
- M4: inputs table std is NaN for one sample, no numpy warning.
- Tests: xfail marks removed; new tests in `tests/unit/test_qa_monte_carlo.py`. Note: `test_demo_flight` fails if run after `simulations/test_monte_carlo.py` in one process (that test registers `wind.mine` globally); it passes alone, not caused by this work.
