# QA Report — RP-024 (fin pressure drag, `fins_drag.py`)

## Кратко (RU)

Проверка `fin_pressure_cd` (commit 788446e, stage «OpenRocket aero», волна 2, тикет RP-024).
Все 10 пунктов чек-листа пройдены самостоятельными независимыми вычислениями (не через тесты
разработчика): три ветки по числу Маха (3.89), `square == stagnation_cd` точно (3.90), поправка
на стреловидность `cos²Γ_L` (3.91), багфикс "stale geometry.fins" подтверждён отдельным
состязательным кейсом (разные `FinSet` у `geometry` и у переданного аргумента — функция
использует именно переданный), три различных множителя задней кромки (3.92), таблица профилей
даёт три разных значения, толщина входит только один раз (линейно, через `N·t·s`, без
дублирования с `friction_cd`), пересчёт к `S_ref` корректен. Полный прогон тестов, ruff
check/format, `test_model_docs.py`, `test_layering.py` — все зелёные (627 passed). Дифф коммита
ограничен заявленными файлами. Дефектов не найдено, блокеров нет.

## Status: PASS — no defects found (0 blocker / 0 major / 0 minor)

## Checklist results

1. **Leading edge, three Mach branches (3.89).** Independently hand-computed `Ma=0.5` (low,
   `0.1274556132`), `Ma=0.95` (mid, `0.9107500000`), `Ma=1.5` (high, `1.0125185185`) and recovered
   the implied leading-edge term from `fin_pressure_cd`'s output (`profile="airfoil"`,
   `sweep_length=0.0` so TE=0 and sweep correction is a no-op). Exact match (diff `0.00e+00`) on
   all three. Boundary at `Ma=1.0`: continuous (`0.8215000018` vs `0.8215000006`, within float
   noise). Boundary at `Ma=0.9`: small real jump (`0.9987558446` → `0.9999999982`, ~1.2e-3), as
   the module docstring claims — no gap, no unexpected overlap. PASS.
2. **`square` leading edge `== stagnation_cd(mach)` exactly.** Computed `fin_pressure_cd` for
   `profile="square"` across `mach=[0.0, 0.3, 0.8, 1.0, 2.0, 3.5]`, backed out the LE term, and
   compared directly against my own call to `stagnation_cd` imported from `stagnation.py` (not
   the developer's test). Max diff `1.11e-16` (float noise). PASS.
3. **Sweep correction.** Built two `FinSet`s differing only in `sweep_length` (`0.0` vs `0.037`,
   `semispan=0.08`), ran both through `fin_pressure_cd`, and confirmed the ratio equals
   `cos(atan(0.037/0.08))**2` to 1e-15. PASS.
4. **Staleness-bug fix, adversarial case.** Built `geometry` from one `FinSet` (`profile=
   "rounded"`, `sweep_length=0.01`, `semispan=0.10`, `thickness=0.003`, `count=2`) and called
   `fin_pressure_cd` with a deliberately different `FinSet` (`profile="square"`, `sweep_length=
   0.06`, `semispan=0.12`, `thickness=0.009`, `count=5`) — different on every field the bug class
   touches, including `profile` itself (dispatch). Output matched the expectation computed from
   the **passed** fins exactly (`0.10012953956985975` both sides) and did *not* match the
   stale-`geometry.fins` computation (`gamma_l` would have been `0.0997` instead of the actual
   `0.4636`; `frontal_area` would have been `0.0006` instead of the actual `0.0054`). Bug
   genuinely fixed. PASS.
5. **Trailing edge multipliers (3.92).** At `Ma=0.7`, using my own `base_cd_component(mach)` call:
   square TE `== base_cd` exactly (`0.1837`), rounded TE `== 0.5*base_cd` exactly (`0.09185`),
   airfoil TE `== 0.0` exactly. PASS.
6. **Full profile table.** Same fixture (`Ma=0.5`), three profiles: `square=0.034925`,
   `rounded=0.012713`, `airfoil=0.009906` — three genuinely distinct values, none coincidentally
   equal. PASS.
7. **Thickness double-count check.** `grep thickness` in `fins_drag.py` hits exactly one
   computation site (`fin_frontal_area = fins.count * fins.thickness * fins.semispan`, the
   (3.93) reference-area normalization) plus docstring prose — no second thickness-based term.
   Confirmed empirically too: tripling `thickness` (holding everything else fixed) scales the
   output by exactly `3.0` (pure linear pass-through of the frontal-area reference, not a
   thickness-squared or `(1+2t/c̄)`-style correction that would indicate double-counting with
   `friction_cd`). PASS.
8. **`S_ref` referencing.** Doubling `reference_diameter` (0.2→0.4) quarters `reference_area`
   (`π/4·d²`) and the output scales by exactly `1/4` (`ratio == 4.0` small/large). Confirms the
   output is genuinely at `S_ref`, same convention as prior tickets. PASS.
9. **Regression, independently run in this worktree:**
   - `uv run pytest -q` → `627 passed`
   - `uv run ruff check .` → `All checks passed!`
   - `uv run ruff format --check .` → `163 files already formatted`
   - `uv run pytest tests/test_model_docs.py -q` → `20 passed`
   - `uv run pytest tests/test_layering.py -q` → `47 passed`
   All green. PASS.
10. **Scope.** `git show --stat 788446e` → only
    `src/rocket_physics/models/aerodynamics/openrocket/fins_drag.py` (new, 117 lines) and
    `tests/unit/models/aerodynamics/test_openrocket_fins_drag.py` (new, 350 lines) touched.
    Matches the declared change. PASS.

## Coverage assessment

The developer's own test file (`test_openrocket_fins_drag.py`) independently restates (3.89)
rather than importing the private helper, covers all three Mach branches, both boundaries, the
`square`/`rounded`/`airfoil` dispatch, the sweep correction, the `S_ref`/frontal-area rescale, and
already has a dedicated regression test for the exact staleness-bug class (mismatched
`geometry.fins` vs passed `fins`). My independent verification (separate fixtures, separate
hand-computed oracles, a harder adversarial staleness case with every field mismatched including
`profile`) reached the same conclusions through different code paths — no daylight between the
two. No gaps found in coverage for this ticket's acceptance criteria.
