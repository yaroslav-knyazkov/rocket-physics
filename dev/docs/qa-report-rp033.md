# QA report RP-033 (commit 974f8fb, branch wt/stage4-aero)

## Кратко (RU)

- Вердикт: RP-033 принят, блокеров и major нет. Полный прогон (exit 0), test_model_docs, test_layering, ruff check/format - зелёные.
- Собственный scipy (наклон, рельса, высота площадки, Мах>1, локальная скорость звука) совпадает с пакетом до ~0.05 м по апогею (6 случаев); существующие сценарии с постоянной атмосферой бит-в-бит как на origin/main.
- Минор: утверждение "0.2%" верно только для демо-мотора; для долгого горения (10 с) таблица без переключения даёт -1.2% (60 м), для быстрых 0.3-0.5%.
- Минор: проверка раннего отказа по NaN-Маху не ловит пользовательскую модель, которая отвечает числом на NaN (np.where / nan_to_num) - тихий неверный результат; рекомендация: проба при двух конечных Махах или флаг `needs_mach`.
- Минор: в списках params работает мягкая коэрция (True->1.0, "2"->2.0), NaN не переживает JSON.
- FX27 сценарий: подтверждено, на ветке невалиден из-за RP-017/RP-029 (не RP-033): нужны типизированная геометрия (nose, forward_tube, fins) и motor.propellant_station, плюс согласованность diameter/area/length; сообщения о несоответствии хорошие, о недостающих полях - слабые, подсказки по миграции нет.
- Мутационная проверка: 5 из 5 мутантов убиты. Добавлен tests/unit/test_qa_rp033.py (27 passed, 1 strict xfail).

## Defect list

| ID | Severity | Summary |
|---|---|---|
| QA-RP033-1 | minor | Early Mach check misses custom models finite on NaN Mach (silent wrong drag); raw ValueError from models that raise on NaN |
| QA-RP033-2 | minor | Note claims ~0.2% for coasting table; up to 1.2% (60 m) for 10 s burn |
| QA-RP033-3 | minor | list params: lax coercion of bool/str/tuple items |
| QA-RP033-4 | minor | NaN/inf in list params accepted; JSON dump writes null, cannot reload |
| QA-RP033-5 | minor | FX27-type scenarios break on the branch (RP-017/029 required fields); weak "Field required" messages, no migration hint |
| QA-RP033-6 | minor | HEAD flight test claims Mach 1 crossing but peaks at Mach 0.89; only d=1 |
| QA-RP033-7 | note | Flat Mach table + constant atmosphere raises (false alarm, defensible) |

Also: an existing resolution test emits the new shoulder UserWarning (noise in the suite output).

## A. FX27 scenario on this branch (extra task)

File: `cles-fx27/simulation-3/src/simulation/fx27_pro54_flight.toml`. Confirmed: VALID on origin/main, INVALID on this branch.
Cause is NOT RP-033: the earlier branch tickets RP-017 (typed `VehicleGeometry`) and RP-029 (`Motor.propellant_station`) made these fields required; origin/main still takes a free-form `geometry` dict.

Errors on this branch (4, pydantic `Field required`): `rocket.geometry.nose`, `rocket.geometry.forward_tube`, `rocket.geometry.fins`, `motor.propellant_station`. The file's `geometry = { nose_length, body_length, fin_count }` is the old free-form shape.

What the user must change:
1. Replace `rocket.geometry` by typed tables: `[rocket.geometry.nose]` (length, base_diameter, shape in conical/ogive/ellipsoid/power/parabolic/haack), `[rocket.geometry.forward_tube]` (length, diameter), `[rocket.geometry.fins]` (count, root_chord, tip_chord, semispan, sweep_length, thickness, profile, station). Optional: mid_transition, aft_tube, launch_lug, ...
2. Add `motor.propellant_station` (m aft of the nose tip, >= 0).
3. Make them consistent: `rocket.reference_diameter` = largest geometry diameter (0.08), `reference_area` = pi/4 d^2 (file's 0.005026 already fits), `rocket.length` = geometry total length (nose + tubes = 2.0), `fins.station` within 0..total_length.
Verified: nose 0.5/0.08 + tube 1.5/0.08 + 4 placeholder fins (station 1.5) + `propellant_station = 1.5` validates.

Do the messages say so? Partly.
- Consistency messages are good and name the value to use: `reference_diameter=0.08 does not match geometry.reference_diameter=0.1 (max diameter set by nose.base_diameter)`; likewise area, `length=... does not match geometry.total_length=...`, `fins.station=1.8 does not lie on a body component (0 <= station <= total_length=1.5)`.
- Missing-field messages are weak: `rocket.geometry.nose  Field required` x3, no hint that `nose_length/body_length/fin_count` are obsolete or what sub-fields are needed; `motor.propellant_station  Field required` gives no meaning or unit. No migration note anywhere.
- Defect QA-RP033-5 (minor, UX/docs): breaking schema change without migration hint. Recommend a changelog/README note and a custom error text.

## B. ModelSelection.params list[float] (item 1)

Probed (own script + tests in `tests/unit/test_qa_rp033.py`):
- Scalars keep their type (True->bool, 1->int, 1.5->float, "1.5"->str); the union order is safe.
- `[1, 2]` -> `[1.0, 2.0]` (floats); `[]` accepted; nested lists, `["a"]`, `[None]`, dict rejected.
- JSON round trip of a Scenario with the full 165-point table is exact; TOML arrays with integer entries validate (floats on read).
- Lax-mode coercions (pydantic default), all in lists: `[True, False]` -> `[1.0, 0.0]`, `[1, "2"]` -> `[1.0, 2.0]`, tuple -> list. Minor, QA-RP033-3.
- NaN/inf are accepted in lists; `model_dump_json` writes NaN as `null` and the JSON then fails to load back (`list[float]` rejects None). Same already true for scalar NaN. Minor, QA-RP033-4 (a table with NaN would fail later anyway).
- Existing scenarios unchanged: 18 runs (6 variants x d=1,2,3, constant atmosphere, linearized aero, rail) bit-identical (SHA of trajectory + metrics) between origin/main src and this branch.

## C. End-to-end with an own scipy integration (item 2)

My own reference (`tests/unit/test_qa_rp033.py::_own_flight`, and `scratchpad` scripts): d=2 point mass, rail phase with hold-down then free gravity turn, ISA troposphere, local Mach `|V|/a(h)`, `np.interp` on the geometry-built table, rtol 1e-10. Package (RK4 step 0.01) vs own:

| case | package apogee, m | own, m | max local Mach |
|---|---|---|---|
| 89.9 deg, site 100 m, F 3000-4000 N | 2677.761 | 2677.808 | 2.04 |
| 70 deg, site 2000 m, F 3000-4000 N | 4738.995 | 4739.082 | 2.25 |
| 60 deg, site 1500 m, F 1000-1500 N | 2655.201 | 2655.238 | 0.93 |
| 75 deg, rail 6 m, site 100 m | 1422.117 | 1422.161 | 0.89 |
| 80 deg, site 3000 m | 4596.166 | 4596.221 | 0.97 |
| 85 deg, F 6000-8000 N, burn 3 s | 5822.556 | 5823.140 | 4.10 (table ends at Mach 3, clamped) |

Rail exit speed and x at apogee also agree (exit v identical to 3 decimals; x within ~0.3 m of 1050 m). Local Mach confirmed: a reference using the sea-level speed of sound gives 5 to 58 m different apogees (e.g. 4739.1 vs 4722.5), so the check discriminates, and the package follows the local value.
Observation (minor, QA-RP033-6): the HEAD test `test_drag_table_from_geometry_lowers_the_apogee_...` is commented as taking the rocket through Mach 1, but with its 1000-1500 N motor the max Mach is 0.89 (it only passes the transonic rise). My parametrised tests add true supersonic cases; HEAD test only vertical d=1.
Known debt (not new): the table is built at one reference altitude (site elevation) for density/viscosity; at 5-10 km the Reynolds number is off. Not quantified here.

## D. Coasting table vs switching at burnout (item 3)

Own scipy, same flight with (a) coasting table throughout (what the code does), (b) burning table throughout, (c) burning table until burnout then coasting:

| motor | coast-only vs switched | burn-only vs switched |
|---|---|---|
| demo strong 1000-1500 N, 2 s (notes) | -0.2% (3.4 m) | |
| 3000-4000 N, 2 s, 89.9 deg | -0.48% (-12.9 m) | +0.70% |
| 3000-4000 N, 2 s, 70 deg, 2000 m | -0.26% (-12.6 m) | +0.44% |
| 1500 N, 10 s burn, 3 kg propellant | **-1.17% (-60.2 m)** | +0.23% |
| 6000-8000 N, 3 s, Mach 4 | -0.51% (-29.6 m) | +0.62% |

Verdict: the "~0.2%" claim holds only for the demo motor. For a long-burning motor the coasting table underestimates apogee by 1.2% (60 m at 5 km), for fast motors 0.3-0.5%. Direction is conservative (more drag); the burning table is 0.4-0.6% in the other direction. Defect QA-RP033-2 (minor): correct the note's figure, state the dependence on burn duration; switching needs a protocol change as the note says.

## E. Early failure for Mach-dependent aero (item 4)

Probe: calls `aero.coefficients` with NaN Mach when the atmosphere has no speed of sound; non-finite drag -> `ModelError`.
- `tabulated` + `constant`: ModelError "... depends on Mach number ... speed of sound" (correct).
- `tabulated` + `isa`, `linearized` + `constant`, `linearized` + `isa`: run, no false alarm.
- Single-point tabulated + constant: runs (np.interp of one point is constant): correct.
- Flat table (`cx=[0.4,0.4]`) + constant: raises (np.interp(NaN)=NaN). Defensible false alarm, trivial (QA-RP033-7, note only).
- Custom registered model, Mach dependent but finite for NaN (`np.where(mach < 1, 0.3, 0.6)`, or `np.nan_to_num(mach)`): NOT detected. The run proceeds silently with Mach treated as NaN/0 (`np.where` picks the supersonic branch: apogee 157.71 vs 159.48 m with a plain 0.3). Defect QA-RP033-1 (major-ish for custom models, minor for built-ins; I rate **minor** since only the two built-in aero models exist today and detection is documented as a probe). Recommendation: probe two finite Machs (e.g. 0.3 and 1.5) and compare, or a declared `needs_mach` flag on the model entry.
- Custom model that raises on NaN: raw `ValueError`, not `ModelError` (minor; same item).
- Test `test_custom_mach_dependent_model_is_caught_even_if_it_answers_for_nan` is a strict xfail documenting QA-RP033-1.

## F. Table builder validation and warnings (item 5)

- D-5 grid: empty, NaN, inf, negative, descending, repeated, scalar, 2-D all raise ModelError; Mach 0 builds a finite positive table. OK.
- D-3 warning: appears with a shoulder geometry and Mach > 1, silent for a subsonic grid and for geometries without a shoulder even when supersonic. OK. `build_linearized_aero_config` with reference Mach > 1 raises ModelError (fin slope subsonic only): loud, OK.
- D-6 `static_margin` rejects NaN/inf/0/negative caliber. OK.
- Observation: the table builder accepts Mach > 1 while the fin normal-force model does not; tables only use drag, so fine.

## G. Mutation check of HEAD tests

Mutants made in a copy of src (never in the tree), run against the HEAD tests:
- remove `list[float]` from the union: killed (`test_params_accept_a_list_of_floats...`).
- revert `isfinite` in `static_margin`: killed (nan and inf params).
- drop empty/finite/non-negative grid checks: killed (empty, NaN, negative, inf cases).
- disable the shoulder warning: killed (`test_table_builder_warns_about_the_supersonic_shoulder`).
- disable the early speed-of-sound check: killed (`..._fails_before_the_run`).
All 5 killed.
