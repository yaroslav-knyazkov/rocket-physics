# QA Report — RP-022 (OpenRocket nose-cone pressure drag: stagnation.py, stoney_data.py, nose_wave.py)

## Кратко (RU)

**Вердикт: PASS.** Независимая проверка RP-022 (stagnation.py / stoney_data.py / nose_wave.py)
подтвердила весь заявленный функционал. Регрессия: 582/582 pytest, ruff check/format, test_model_docs.py
(20/20), test_layering.py (47/47) — все зелёные, подтверждено самостоятельным прогоном. Дефектов не
найдено (0 blocker, 0 major, 0 minor).

Обе развилки-«judgment calls» проверены самостоятельным пересчётом (не повторным запуском тестов
разработчика) и подтверждены корректными:
1. Квадратичная «мостовая» кривая на [1.0, 1.3] в `Ma-1` по трём условиям — переизвлечена вручную,
   совпадает с кодом ровно (не приблизительно).
2. **Ma=0.8 трактовка подтверждена**: буквальная экстраполяция «мостового» полинома назад к Ma=0.8
   действительно даёт нефизичный результат (C_D = -0.349 при fineness=3.0, C_D = -0.437 при
   fineness=5.0 — отрицательный, как и описано) — отклонение от буквального чтения было оправдано,
   не просто удобно. Принятая трактовка через `beta=sqrt(|Ma²-1|)` в точке 0.8 даёт гладкие
   положительные значения на тех же finenesses.

Все 9 таблиц Stoney C3 сверены побайтово с verbatim Java-источником — точных совпадений, опечаток не
найдено. Коэффициент 0.82 подтверждён как ogive-only (единственное вхождение в модуле, ratio ogive/
conical точно равен `0.72*(k-0.5)²+0.82` в k=0,0.5,1) — это именно тот баг, ради исправления которого
затевалась вся волна. Площадь-референс подтверждена (своя фронтальная площадь носа, не `S_ref`, нет
упоминаний `S_ref`/`reference_area` в вычислительном коде). Guard-фикс и lazy-eval рефакторинг из
code-review подтверждены независимо (свой edge case + ручная eager-реконструкция с совпадением до
машинного эпсилон). Единственное информационное замечание — врождённый разрыв ~0.0051 в `stagnation_cd`
на Ma=1 (из самой формулы OpenRocket, не ошибка реализации) — уже задокументирован и протестирован
разработчиком как ожидаемый, замечание не является дефектом.

## Scope

Commit under review: 977e8ab. Files: `stagnation.py`, `stoney_data.py`, `nose_wave.py` (openrocket aero
package) plus tests. Verification plan per orchestrator ticket (10 items). This report is written
incrementally; each numbered section below corresponds to one verification item.

`git show --stat 977e8ab` confirms only the declared files were touched: `dev/docs/rp022-notes.md`,
`__init__.py` (re-exports), `nose_wave.py`, `stagnation.py`, `stoney_data.py`, and their three test
files. No scope creep. **Item 10: PASS.**

## 1. Table transcription accuracy — PASS

Compared every one of the nine tables in `stoney_data.py` against `stoney-c3-research-notes.md` §1's
quoted verbatim Java source, number by number (Mach points AND C3 values), both arrays, for all nine
tables: `ELLIPSOID_C3`, `X14_C3`, `X12_C3`, `X34_C3`, `VON_KARMAN_C3`, `LV_HAACK_C3`,
`PARABOLIC_FULL_C3`, `PARABOLIC_12_C3`, `PARABOLIC_34_C3`. Every literal matches byte-for-byte,
including trailing-zero formatting (e.g. `0.110` not `0.11`) and point counts (7/9/9/10/10/9/8/9/8
points respectively — all match the Java source's array lengths). No transposition, no dropped
point, no typo found.

## 2. `c3_at` boundary rules — PASS (own tests, 2 tables beyond the developer's)

Developer's own tests exercised the below-first-point rule on `VON_KARMAN_C3`/`ELLIPSOID_C3` and the
above-last-point rule on `ELLIPSOID_C3`. Independently re-tested both rules on `X12_C3` and
`PARABOLIC_FULL_C3` (different tables):

- `c3_at(X12_C3, [0.5])` (below first point 0.925) → `0.0` as expected.
- `c3_at(X12_C3, [5.0])` (above last point 2.0) → `0.078` (flat extrapolation of the last value),
  as expected.
- `c3_at(PARABOLIC_FULL_C3, [0.3])` (below first point 0.95) → `0.0` as expected.
- `c3_at(PARABOLIC_FULL_C3, [10.0])` (above last point 1.7) → `0.108` as expected.
- Boundary-inclusivity edge case on `ELLIPSOID_C3` (whose own first literal is `0.110`, not `0`):
  at exactly `Ma=1.2` → `0.110` (table's own first value, not the below-rule's `0`); at
  `Ma=1.1999999` (epsilon below) → `0.0`. Confirms the `<` (strict) comparison in
  `np.where(mach_a < mach_points[0], 0.0, interpolated)` is the correct choice — the table's own
  first point is honored, not zeroed out.

## 3. `stagnation_cd`/`stagnation_pressure_ratio` hand computation — PASS, one informational note

Hand-computed `stagnation_pressure_ratio` at Ma = 0.5, 1.0, 1.0000001, 2.0 against the raw (B.1)
formulas; all matched to the printed precision (diff = 0.00e+00 in every case, i.e. exact at
float64 precision).

At `Ma = 1.0` the subsonic-branch formula gives `1.275` and the supersonic-branch formula
(evaluated artificially at Ma=1, which the real code never selects there) gives `1.281` — a
`0.006` ratio gap, i.e. `0.85 * 0.006 = 0.0051` in `C_D` terms. This is **not an implementation
defect** — it is inherent in the (B.1) formula pair as given by OpenRocket's own
`calculateStagnationCD` (verified against `stoney-c3-research-notes.md` §1's quoted Java: the two
branches are literally different polynomials that do not analytically agree at the switch point).
The developer's own test suite already documents and bounds this exact discontinuity
(`test_the_two_branches_disagree_only_slightly_at_mach_one`, asserting `1e-6 < |jump| < 0.01`) with
a comment citing the same ~0.0051 figure. No action needed; flagging here only because the ticket
explicitly asked to check this point.

## 4. The 0.82 ogive-only claim — PASS

`nose_pressure_cd("ogive", k, fineness, 0, mach) / nose_pressure_cd("conical", 0, fineness, 0,
mach)` computed at the same fineness/Mach for `k = 0.0, 0.5, 1.0`: ratios were exactly `1.0, 0.82,
1.0`, matching `0.72*(k-0.5)**2 + 0.82` exactly (`1.0`, `0.82`, `1.0`) at every tested `k`.
`grep -n "0.72\|0.82" nose_wave.py` returns exactly one site: inside `_ogive_pressure_cd`'s
docstring and its single `factor = 0.72 * (parameter - 0.5) ** 2 + 0.82` line. No other shape
function (`_conical_pressure_cd`, `_ellipsoid_pressure_cd`, `_power_pressure_cd`,
`_parabolic_pressure_cd`, `_haack_pressure_cd`) references either literal. This is exactly the bug
class this stage exists to fix (the user's MATLAB misapplying 0.82 to a Haack nose) — confirmed
absent here.

## 5. The two interpolation judgment calls — PASS (independently re-derived)

**Quadratic bridge [1.0, 1.3] in `t = Ma-1`:** re-derived the coefficients by hand from the same
three stated conditions (value+derivative at `Ma=1` from (B.6)/(B.5), value at `Ma=1.3` from the
generalized (B.4)) and solved `a = (cd_at_1.3 - b*0.3 - c)/0.09` independently — this is indeed the
unique quadratic satisfying exactly those three conditions (no four-condition Hermite is possible
without an unstated fourth condition, as the module docstring claims). The code's `a_coeff` formula
matches this derivation exactly.

**Ma=0.8 reading — the critical check.** Constructed the rejected alternative independently: built
the same bridge quadratic (using the code's own (B.4)/(B.5)/(B.6) building blocks) and evaluated it
**backward**, outside its own [1.0, 1.3] domain, at `Ma = 0.8`:

| fineness | bridge-extrapolated value at Ma=0.8 | sign |
|---|---|---|
| 3.0 | **-0.349350** | unphysical (negative C_D) |
| 5.0 | **-0.436775** | unphysical (negative C_D) |

Both are clearly negative, confirming the deviation documented in `rp022-notes.md` and the module
docstring was **genuinely necessary**, not a convenience. For comparison, the accepted
`beta = sqrt(|Ma²-1|)`-at-0.8 reading gives positive, well-behaved fit targets at the same
finenesses (0.193756 at f=3.0, 0.103712 at f=5.0, both with positive exponents ~1.26/1.42). **Item
5 verdict: the Ma=0.8 judgment call checks out — confirmed independently, not just trusted.**

## 6. Power/parabolic/haack breakpoint exactness — PASS (own constructed tests)

At fineness=4.0, mach=[0.5, 1.5, 2.5], constructed independent breakpoint tests (not reusing the
developer's fixtures) for all 11 defined breakpoints across the three parametric shapes:

- `power`: n=0.0 exactly reproduces `stagnation_cd(mach)`; n=0.25/0.5/0.75 exactly reproduce
  `X14_C3`/`X12_C3`/`X34_C3` run through my own independent (B.9) reimplementation; n=1.0 exactly
  reproduces `nose_pressure_cd("conical", ...)`. All `np.array_equal` (bit-exact, not
  `np.allclose`).
- `parabolic`: k=0.0/0.5/0.75/1.0 exactly reproduce conical / `PARABOLIC_12_C3` / `PARABOLIC_34_C3`
  / `PARABOLIC_FULL_C3`, all bit-exact.
- `haack`: C=0.0/1.0 exactly reproduce `VON_KARMAN_C3`/`LV_HAACK_C3`, bit-exact.

All 11 breakpoints reproduce their own table's output exactly, not approximately, as required.

## 7. Code-review fixes — PASS (own edge case + eager-reconstruction spot check)

**Guard fix (negative fit target):** reproduced the developer's own repro case
(`fineness=3.0, joint_angle_deg=60.0`) — `ModelError` raised as expected, target reported as
`-0.406`. Constructed my own independent edge case (`fineness=10.0, joint_angle_deg=80.0`, a more
slender nose with a larger joint angle) — `ModelError` also raised correctly, target `-0.729`. A
mild control case (`fineness=3.0, joint_angle_deg=0.0`) does **not** raise, confirming the guard
doesn't over-trigger on ordinary inputs.

**Lazy-evaluation refactor:** manually reconstructed the "eager" full-formula blend for two
interior parameter values the fast lazy path would otherwise skip nodes for (`power` n=0.6,
bracketed by X12/X34, weight 0.4; `power` n=0.9, bracketed by X34/conical, weight 0.6) by computing
`(1-w)*node_low + w*node_high` from first principles using my own (B.9) reimplementation and the raw
`_conical_pressure_cd` call. Compared against the actual lazy-evaluated `nose_pressure_cd` output:
identical to within `6.9e-18` (machine-epsilon floating-point reordering noise only, not a
behavioral difference). Confirms the refactor is behavior-preserving as claimed.

## 8. Area-referencing — PASS

`grep -n "S_ref\|reference_area\|frontal"` over `nose_wave.py` returns four hits, all inside
docstrings explicitly stating the convention ("referenced to the nose's own frontal area, NOT
`S_ref`" — module docstring and `nose_pressure_cd`'s own docstring); zero occurrences in any
computational code path. No rescale by any reference/frontal area constant happens anywhere in
`_conical_pressure_cd`, `_ogive_pressure_cd`, `_stoney_b9`, or any of the parametric blends — the
returned `C_D` is the bare (3.86)-(3.87)/(B.x) formula value, unscaled. Confirmed true as claimed.

## 9. Regression — PASS, independently run

| Command | Result |
|---|---|
| `uv run pytest` (full suite) | **582 passed**, 12.01s |
| `uv run pytest` (three new RP-022 test files, isolated) | **60 passed**, 0.78s |
| `uv run ruff check .` | All checks passed! |
| `uv run ruff format --check .` | 157 files already formatted |
| `uv run pytest tests/test_model_docs.py` | **20 passed** |
| `uv run pytest tests/test_layering.py` | **47 passed** |

All green, matching the commit message's own claim (582/582).

## 10. Scope — PASS

See "Scope" section above — `git show --stat 977e8ab` confirms only the declared RP-022 files were
touched.

## Additional informational notes (not defects)

- **Haack parameter-range remapping.** `architecture-openrocket-aero.md` §7.3 describes
  OpenRocket's own internal haack blend coordinate as `p = 3C` with `C ∈ [0, 1/3]`, but
  `nose_wave.py`'s `_haack_pressure_cd` blends directly over this project's own
  `SHAPE_PARAMETER_RANGES["haack"] = (0.0, 1.0)` (a pre-existing RP-017/018 decision, not introduced
  by this ticket). The module's own docstring explicitly flags and justifies this relabeling ("both
  ends map to the same two tables either way"). Verified this is consistent with
  `config/geometry.py`'s actual range table and is not a silent deviation — it's documented in the
  code itself. Not a defect; flagged for completeness since the ticket asked for a careful
  cross-check of parameter handling.
- `rp022-notes.md`'s own flagged open item for RP-023 (missing `joint_angle_deg` field on
  `Transition`) is correctly out of this ticket's module boundary and does not affect RP-022's own
  correctness — noted only for continuity, not a defect against this ticket.

## Defect summary

**0 blocker, 0 major, 0 minor defects found.** No code changes needed. This ticket is ready to
proceed to the next stage.


