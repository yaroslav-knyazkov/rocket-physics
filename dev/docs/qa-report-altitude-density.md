## Кратко (RU)

- Вердикт: PASS, блокеров нет. Плотность и скорость звука берутся на текущей высоте в каждой стадии RK4, по каждому члену ансамбля (свободный полёт и рельса).
- Траектории с постоянной атмосферой побайтово совпадают с origin/main (16 прогонов FX27: разные углы рельсы 45-90 град, высоты площадки 0/160/1500 м).
- ISA совпадает с таблицей на 0/1/5/11 км (T, p, rho, a); высота площадки не учитывается дважды (h0 = абсолютная высота).
- FX27 с ISA: апогей 3593.66 м AGL на 25.69 с (мой scipy: 3593.62 м, 25.691 с); при постоянной плотности 3388.48 против 3388.44 м. Посадка и дальность тоже сходятся.
- ISA берёт стандартный уровень моря (T0=288.15 К, p0=101325 Па), а не условия площадки; в сценарии нет полей T/p/rho площадки. Для FX27 плотность 1.2063 = ISA(160 м) - согласуется.
- Выше 11 км модель молча экстраполирует (плотность: +9% на 15 км, +8% на 20 км, -44% на 30 км), ModelError с 44.33 км. Оценка: minor (документированное ограничение), но тихая ошибка - рекомендую предупреждение/ошибку выше 11 км или многослойный ISA.
- Мутационная проверка: 5 из 6 мутантов убиты; выживший (сдвиг высоты +160 м) - слабая чувствительность теста на площадке; добавлены QA-тесты.
- ruff check/format, test_model_docs - чисто.

# QA report: altitude-dependent density (stage `altitude-density`)

Status: PASS. Blockers: none. Defects: 0 major, 3 minor (below).

Scope: `git diff origin/main -- src tests` (rhs_point.py, flight.py, isa.py, registry.py + tests).
Old reference source: `git archive origin/main src` extracted to the scratchpad (`qa_old/`).

## 1. Drag at current altitude (spec 1)

Code review: `drag(t, h, |V|)` is called inside `rhs` and the rail `rhs` with `h = _scalar_field(y, "h")`, i.e. the per-member state, so every RK4 stage sees the stage altitude. `_aero_drag_from_models` passes it to `atmosphere.state` and divides speed by `speed_of_sound` at that altitude. `h` is absolute altitude (y0.h = Site.elevation, flight.py:410).
Mutation evidence (section 7) confirms free-flight and rail paths are each exercised by a test.

## 2. Constant atmosphere is bit-identical (spec 2)

Same script (`scratchpad/qa_bit.py`) run against old src (PYTHONPATH to `git archive` copy; import path verified) and new src. 16 FX27 trajectories: rail elevation in {84, 60, 45, 89, 90} x site elevation in {160, 0, 1500} (all that completed) plus a changed c_x0. Comparison `ndarray.tobytes()` equality: all 16 identical, no differing keys.

## 3. ISA from a scenario; table values; site conditions (spec 3)

`atmosphere = {name="isa"}` resolves (provenance shows "isa"). Values vs published ISA table (model / table):

| km | T K | p Pa | rho kg/m3 | a m/s |
|---|---|---|---|---|
| 0 | 288.15/288.15 | 101325.0/101325.0 | 1.22500/1.2250 | 340.29/340.294 |
| 1 | 281.65/281.65 | 89874.6/89874.6 | 1.11164/1.1117 (-0.01%) | 336.43/336.434 |
| 5 | 255.65/255.65 | 54019.9/54019.9 | 0.73612/0.73643 (-0.04%) | 320.53/320.545 |
| 11 | 216.65/216.65 | 22632.0/22632.1 | 0.36392/0.36392 | 295.07/295.07 |

(rho deviations are the table's 4-5 digit rounding of the standard's constants; not a defect.) Added as `test_isa_matches_published_table`.

Site above sea level: no double counting. The altitude fed to the atmosphere is absolute `h` (starts at `site.elevation`); a run with site.elevation=1500 matches an independent scipy integration with rho=ISA(h_abs) and differs from both ISA(h+1500) and ISA(0).

Which conditions does ISA use: the standard sea level (T0=288.15 K, p0=101325 Pa), always. `IsaTroposphereConfig` has no parameters and the scenario `Site` has no pad temperature/pressure/density field, so measured pad conditions cannot be given at all. Misleading potential: FX27 pad density 1.2063 is exactly ISA(160 m) (library gives 1.20629), so the two modes agree at the pad for that file, but on a hot/cold or high-pressure day the real pad density differs by several percent and the user cannot express that with `isa` (they must use `constant`, which then does not thin with altitude). Documentation should say "standard day, not site weather".
- D-1 (minor): ISA ignores real pad conditions; undocumented in the user-facing selection (class docstring says "no free parameters"). Suggest a note in the model docs (and optionally a future `temperature_offset` / pad-measured option).

## 4. FX27 with ISA vs independent scipy (spec 4)

Independent model (`scratchpad/qa_scipy.py`): rail phase (hold-down, 12 m), then planar free flight with gravity turn, linear thrust interpolation, linear mass flow, Cd 0.5, rtol 1e-11. Rail elevation 84 deg.

| case | quantity | scipy | library |
|---|---|---|---|
| constant 1.2063 | apogee AGL | 3388.44 m | 3388.48 m |
| | apogee time | 24.545 s | 24.54 s |
| | landing time / ground range / V | 54.215 s / 1128.6 m / 186.27 | 54.22 s / 1128.6 m (769.79/cos133deg) / 186.29 |
| ISA | apogee AGL | 3593.62 m | 3593.66 m |
| | apogee time | 25.691 s | 25.69 s |
| | landing time / ground range / V | 55.773 s / 1258.5 m / 194.10 | 55.78 s / 1258.5 m (858.38/cos133deg) / 194.12 |

Claim confirmed: 3593.7 m at 25.69 s (ISA) vs 3388.5 m (constant), +205 m. Residuals (0.04 m, 0.01 s) are grid/RK4 step-size level. Rail exit speed 58.25 m/s in the reference.

## 5. Above 11 km (spec 5)

IsaTroposphere extrapolates the linear lapse. Versus the standard atmosphere (USSA-1976):

| h | T model/std K | p error | rho model/std | rho error | a model/std |
|---|---|---|---|---|---|
| 15 km | 190.65/216.65 | -4.0% | 0.2112/0.1937 | +9.1% | 276.8/295.1 |
| 20 km | 158.15/216.65 | -20.9% | 0.0953/0.0880 | +8.3% | 252.1/295.1 |
| 30 km | 93.15/226.51 | -77.1% | 0.0100/0.0180 | -44.4% | 193.5/301.7 |

The guard raises `ModelError` at T<=0 (44.33 km; 44 km still returns density ~1e-9, T 2.15 K). Between 11 and 44 km the model returns plausible-looking wrong numbers silently; the ModelError aborts the whole batch when one member crosses 44 km.
Severity: minor for the stated use (the class docstring and error text say troposphere only; sounding-rocket-class flights below 11 km are accurate to <0.1% in rho). It becomes major if a scenario is used for flights above 11 km, because no warning is produced and density errors reach +9% (drag too high, apogee too low at 15-20 km) and -44% at 30 km. Mach (via a) is also off by 6-35%.
- D-2 (minor, recommend decision): choose between (a) raise/warn above 11 km (cheap, honest), (b) add the isothermal 11-20 km and later layers (accurate to 30+ km). Not done here: decision for the orchestrator/user.

## 6. Batch with members at different altitudes (spec 6)

New `test_batch_members_at_different_altitudes_each_use_their_own_density`: 3 members starting at 0/4000/9000 m with ISA-thinning drag; each apogee matches scipy within 0.05 m, batch trajectories equal single-member runs (rtol 1e-12), higher starts gain more altitude. `test_rail_phase_drag_uses_member_altitude`: rail exit speed at 0 vs 9000 m differs (230.0 vs 241.0 m/s) and matches scipy to rel 1e-4.
Observation (not a defect of this diff): `metrics["rail_exit_speed"]` for a batch is a single scalar (here the last member's value), so per-member rail exit speeds are not exposed; the test therefore runs members singly.

## 7. Mutation check (spec 7)

Mutants applied in scratch copies of src (not in the worktree), run on `test_altitude_density.py` + new QA file:

| mutant | killed by |
|---|---|
| free-flight rhs passes altitude 0 | 4 tests (rhs hand-off, scipy apogee, batch, site) |
| rail rhs passes altitude 0 | 2 tests (rail hand-off, rail exit speed) |
| drag callable evaluates atmosphere at altitude 0 | 2 tests (ISA climb, site) |
| remove ISA T<=0 guard | 1 test (lapse breakdown) |
| ISA rho uses p0 instead of p(h) | 5 tests (table 1/5/11 km, ISA climb, site) |
| atmosphere queried at altitude + 160 m (site elevation double count) | SURVIVED |

The survivor: for the demo rocket (low apogee, small drag) a 160 m shift changes apogee by < 0.05 m, so tolerance hides it; a 1500 m shift is caught. D-3 (minor, test sensitivity): there is no scenario-level test that is sensitive to a ~100 m double count; the FX27-scale run (above) shows the effect is observable (3593 vs 3388 m) if a high-drag scenario is used. The new QA site test catches shifts of order 1 km; adding an FX27-like fixture to `tests/data` would close it (not done: scope).

## 8. Run time (spec 8)

FX27 flight, 5 runs each, interleaved old/new on a busy machine (other agents running): constant atmosphere old min 4.02-5.06 s / median 5.77-5.97 s vs new min 4.78 s / median 6.08 s (within noise); ISA new min 5.84 s / median 6.39 s (roughly +5-10% for the real pow/sqrt per stage). No meaningful regression for typical runs.

## Gates

- `ruff check .`: all checks passed. `ruff format --check .`: 141 files already formatted (new QA test file also formatted).
- `tests/test_model_docs.py`: 20 passed.
- New tests: `tests/unit/test_altitude_density.py` (developer, 8) + `tests/unit/test_altitude_density_qa.py` (QA, 7): 15 passed (~60 s, dominated by FX-sized scenario runs).
- Full suite (`pytest -q`, default markers, run once, includes the new QA file): all passed (~410 tests, 100%, exit code 0).
