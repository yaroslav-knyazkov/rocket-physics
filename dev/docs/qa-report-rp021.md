# QA report — RP-021 (skin friction build-up, OpenRocket aero wave 2)

## Кратко (RU)

Тикет RP-021 (`friction.py`: коэффициент трения по режимам Рейнольдса (3.78)-(3.84),
пересчёт к `S_ref` (3.85)) — **принят, без дефектов**. Провёл 7 независимых проверок
физики с собственными числами (не повторял числа разработчика): формулы по режимам
(ламинарный пол, гладкотурбулентный, по шероховатости), жёсткое переключение на `Ma=1`
без сглаживания (разница в скорости изменения на границе ×112 относительно изменения
внутри ветки — явный скачок, не блендинг), правило "пола" `max(rough, turb)` на
собственном кейсе, независимость `R_crit` от `Ma`/`Re` (порог не сдвигается при трёх
разных `Ma`), фикс `RuntimeWarning` на `Ma=0`/`Re=0` (`warnings.simplefilter("error")`
не сработал на 5 граничных входах), guard `ModelError` при несовпадении
`flow.reference_length`/`geometry.total_length` (сработал на относительном расхождении
1e-6, корректно НЕ сработал на 1e-12 — внутри заявленного `rtol=1e-9`), и пересчёт к
`S_ref` на собственной геометрии (ручной расчёт (3.85) совпал с `friction_cd` с
точностью `rtol=1e-9`).

Регрессия: полный прогон `522/522 passed`, `ruff check` и `ruff format --check` чисты,
`test_model_docs.py` (20/20) и `test_layering.py` (47/47) отдельно зелёные. Скоуп коммита
`ab43a23` ограничен `friction.py`, его тестом и уместной правкой `__init__.py`
(докстринг + ре-экспорт двух новых имён) — ничего лишнего.

Единственная находка — не дефект, а наблюдение (см. "Observations" ниже): дизайн-решение
поместить `Ma == 1.0` в subsonic-ветку (`mach_a <= 1.0`) соответствует спеке/докстрингу и
собственным тестам разработчика, но сама спека не определяет явно, какая сторона границы
"правильная" — если бы граница была `< 1.0`/`>= 1.0`, последствия были бы симметричны. Не
блокирует приёмку.

**Вердикт: PASS, 0 дефектов (blocker/major/minor).**

## Scope

Ticket RP-021: `src/rocket_physics/models/aerodynamics/openrocket/friction.py`
- `skin_friction_coefficient(reynolds, mach, roughness, length)` — eqs (3.78)-(3.84)
- `friction_cd(geometry, flow, mach)` — eq (3.85), S_ref referenced
- Commit under test: `ab43a23`

Checklist (from task):
1. Formula correctness per regime (hand re-derivation)
2. Ma=1 hard switch, no blend
3. Floor rule (own case)
4. R_crit independent of Ma/Re
5. Ma=0/Re=0 RuntimeWarning fix (independent provocation)
6. ModelError guard (own case)
7. S_ref referencing (hand-computed check)
8. Regression (pytest, ruff, test_model_docs, test_layering)
9. Scope (git show --stat)

## Method

All independent checks were done with a standalone script
(`qa_rp021_check.py`, kept in the session scratchpad, not committed) that imports
only the two public functions under test (`skin_friction_coefficient`, `friction_cd`)
and re-derives every expected value from (3.78)-(3.85) using plain `math`/manual
arithmetic — none of the expected values were copied from the developer's own test
file (`tests/unit/models/aerodynamics/test_openrocket_friction.py`), and all
`(Re, Ma, roughness, length)` combinations are distinct from that file's fixtures.

## 1. Formula correctness per regime

Own three cases, one per regime, computed independently via `math.log`/`**`:

| Case | Re | Ma | roughness/length | Regime | Expected | Actual | Result |
|---|---|---|---|---|---|---|---|
| A | 500 | 0.2 | 50e-6 / 2.0 | low-Re floor (3.81)+(3.82) | 0.0147408 | 0.0147408 | PASS |
| B | 2e5 | 0.5 | 1e-6 / 1.0 | smooth turbulent (3.78)+(3.82) | 0.006036349942153594 | same | PASS |
| C | 1e8 | 2.5 | 100e-6 / 0.5 | roughness-limited (3.80)+(3.84), floor no-op | 0.0027415555057333915 | same | PASS |

All three regime formulas reproduce exactly (rtol 1e-6, actually matched to full
float precision in the script output).

## 2. `Ma=1` hard switch, no blend

Fixture: `Re=3e6`, `roughness=30e-6`, `length=1.2` (own numbers, distinct from the
dev's `Re=1e6`/`roughness=20e-6` fixture), `Ma ∈ {0.95, 0.999, 1.0, 1.001, 1.05}`.

```
Ma=0.950  actual=0.0032344065  pure_sub=0.0032344065  pure_sup=0.0033028719
Ma=0.999  actual=0.0032004533  pure_sub=0.0032004533  pure_sup=0.0032789401
Ma=1.000  actual=0.0031997426  pure_sub=0.0031997426  pure_sup=0.0032784442
Ma=1.001  actual=0.0032779480  pure_sub=0.0031990312  pure_sup=0.0032779480
Ma=1.050  actual=0.0032532874  pure_sub=0.0031633011  pure_sup=0.0032532874
```

- `Ma=1.0` lands exactly on the pure subsonic (3.82) value (`mach_a <= 1.0` includes
  the boundary in the subsonic branch) — confirmed, no blend applied at the boundary
  itself.
- Rate of change within a branch (`0.95 -> 0.999`, step 0.049): `6.93e-4` per unit Ma.
- Rate of change across the boundary (`1.0 -> 1.001`, step 0.001): `7.82e-2` per unit
  Ma — **112x** the within-branch rate for a step 49x smaller. This is the signature
  of a genuine discrete switch, not a smoothed transition (a blend over any window
  spanning 1.0 would produce a rate comparable to or smaller than the within-branch
  rate, not two orders of magnitude larger).
- `Ma=1.001` and `Ma=1.05` both land exactly on the pure supersonic (3.83) value.

Confirms the single most important behavioral claim of the ticket: the switch at
`Ma=1` is a true hard switch, matching the thesis (not the MATLAB's 0.9-1.1 blend).

## 3. Floor rule, own case

Own fixture: `roughness=80e-6`, `length=1.5` (`R_crit ≈ 1,403,520`), `Re = 2.2*R_crit
≈ 3,087,743`, `Ma=3.2` (supersonic — different Ma and roughness than the developer's
`Ma=2.0`/`roughness=20e-6` case). Independently computed `rough_corr_raw =
1.573049e-03`, `turb_corr = 2.061718e-03`; since `rough_corr_raw < turb_corr`, the
floor rule should select the turbulent value. Actual output: `0.002061718...`,
matching `turb_corr` exactly — floor correctly returns the higher (turbulent) value,
not the raw roughness-corrected one.

## 4. `R_crit` independence from `Ma`/`Re`

Fixture: `roughness=15e-6`, `length=0.8` → `R_crit = 4,158,357.80`. For each of
`Ma ∈ {0.2, 1.4, 2.9}` (spanning subsonic and two supersonic points), evaluated at
`Re = R_crit*0.999` and `Re = R_crit*1.001` and independently classified which branch
formula each output matches (turbulent vs. the floored roughness value). In all three
cases the "below" value matched the turbulent formula and the "above" value matched
`max(roughness_corrected, turbulent_corrected)` computed at that Mach — i.e. the
regime boundary sits at the same `R_crit` regardless of Mach or the Reynolds value
itself; only the compressibility branch and the floor outcome vary with Mach, never
the threshold location. (First pass of this check had a harness bug — reusing a
turbulent-base computed at `Re_below` for the `Re_above` comparison too; fixed by
recomputing it per actual `Re`, after which all three Mach points passed. Noted here
for transparency, not a code defect.)

## 5. `Ma=0`/`Re=0` RuntimeWarning fix

`warnings.simplefilter("error")` active, five edge inputs (own choices, going beyond
the developer's single `Re=0, Ma=0` test):

| Input | Result |
|---|---|
| Re=0, Ma=0 | no warning, 1.48e-2 |
| Re=1.0, Ma=0 | no warning, 1.48e-2 |
| Re=0, Ma=1e-12 | no warning, 1.48e-2 |
| Re=0.0001, Ma=0 | no warning, 1.48e-2 |
| Re=9999.999, Ma=0 | no warning, 1.48e-2 |

No warning/exception on any of the five — confirms the fix (clipping the `np.log`
argument to the floor boundary before the `np.where` selection) generalizes across
the whole low-Re floor region, not just the single `(0, 0)` point the developer's own
test pins.

## 6. `ModelError` guard, own case

Own geometry (4-fin, different dimensions from the developer's 3-fin fixture) with
`total_length = 0.7999999999999999`. Two sub-cases:

- `flow.reference_length = total_length * 1.000001` (relative mismatch ~1e-6, well
  outside the module's own stated `_LENGTH_CONSISTENCY_RTOL = 1e-9`): `friction_cd`
  raised `ModelError` — correct type, correct trigger.
- `flow.reference_length = total_length * (1 + 1e-12)` (relative mismatch inside the
  stated `1e-9` tolerance — representation slop): no exception raised — correct,
  confirms the guard doesn't false-positive on floating-point noise from the normal
  `geometry.total_length` construction path, as the module's own comment claims.

## 7. `S_ref` referencing

Own geometry (`total_length` scaled 1.3x from the dev fixture, 4 fins) and own flow
(`density=1.1`, `a=330.0`, `mu=1.7e-5`), `Ma=1.4` (supersonic, landed in the
roughness-limited regime: `Re ≈ 3.11e7` vs `R_crit ≈ 4.05e6`). Hand-derived `C_fc`
from (3.78)-(3.84)/floor rule independently, then hand-applied (3.85)'s area
bookkeeping (`(1 + 1/(2*fineness)) * wetted_area_body + (1 + 2*t/c̄) * wetted_area_fins`,
divided by `reference_area`) using the geometry object's own already-QA'd derived
properties as inputs. Result matched `friction_cd`'s output to `rtol=1e-9`
(`0.15890413829104158` both). Cross-check: `friction_cd(...) * reference_area`
reproduces `C_fc * (body_term + fin_term)` exactly — confirms the function's output
is genuinely pre-divided by `S_ref`, not left at the wetted-area reference the base
coefficient itself uses.

## 8. Regression

All run independently in the worktree (`D:/Projects - Ongoing/rocket-physics-2-worktrees/openrocket-aero`):

- `uv run pytest -q` → **522 passed** (12.54s) — matches the commit message's claimed count.
- `uv run ruff check .` → **All checks passed!**
- `uv run ruff format --check .` → **151 files already formatted**
- `uv run pytest tests/test_model_docs.py -q` → **20 passed**
- `uv run pytest tests/test_layering.py -q` → **47 passed**

## 9. Scope

`git show --stat ab43a23`:

```
.../models/aerodynamics/openrocket/__init__.py     |  11 +-
.../models/aerodynamics/openrocket/friction.py     | 147 ++++++++++++
.../aerodynamics/test_openrocket_friction.py       | 246 +++++++++++++++++++++
 3 files changed, 402 insertions(+), 2 deletions(-)
```

`__init__.py` diff inspected directly: one docstring sentence updated to mention
`friction.py`, plus the two new re-exports (`friction_cd`, `skin_friction_coefficient`)
added to the import block and `__all__`. No other files touched, no scope creep.

## Observations (non-blocking)

- The choice to put `Ma == 1.0` exactly on the subsonic side (`mach_a <= 1.0`) is
  consistent with the module docstring, the architecture doc §7.2 decision 1, and the
  developer's own test (`test_mach_one_matches_the_pure_subsonic_formula_not_a_blend`).
  Neither the proposal nor the architecture doc states which side of the boundary
  `Ma=1.0` itself belongs to (only that there is no blend) — this is a reasonable,
  documented, tested choice, not a spec violation. Flagging only so a reviewer
  re-checking this ticket later knows the boundary-inclusion direction was a judgment
  call, not dictated by (3.82)-(3.84).

## Defect list

None. 0 blocker, 0 major, 0 minor.

## Verdict

**PASS.** All 9 checklist items independently verified with fixtures distinct from
the developer's own test file; regression suite green; scope clean.
