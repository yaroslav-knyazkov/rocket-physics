# QA Report — RP-027 (normal force / CP / beta extension)

## Кратко (RU)

Полная независимая проверка RP-027 (`normal_force.py`, нормальная сила / ЦД / beta-расширение
Маха) — самого значимого тикета волны 2. Все 15 пунктов технического задания QA пройдены: фикс
наклона носа (больше не хардкод `2.0`, а `2*(d_nose/d_ref)^2`), нулевой вклад цилиндрической
трубы, знак перехода (плюс для раструба, минус для сужения), точный интеграл объёма ЦД для носа
(проверено на НЕконических формах — эллипсоид и степенной профиль — против учебниковых замкнутых
формул, независимых от SciPy), формула объёма усечённого конуса (проверена численным интегралом
с нуля), ЦД пера (3.34, сведено к классическому Барроумену и численно, и алгебраически), главное
расширение — множитель `beta=sqrt(1-Ma^2)`: направление эффекта подтверждено аналитически
(знаменатель строго убывает при росте Ma → наклон строго растёт) и численно на свежей геометрии с
ненулевой стреловидностью, которой в тестах разработчика не было. Граница `ModelError` при
`Ma>1.0` проверена строго (1.0 — ок, 0.999 — ок, 1.0+1e-9 — падает). Таблица интерференции перьев
(N=4..9), `K_T(B)`, сумма по компонентам (3.29) — всё совпало с независимыми расчётами. Признаков
переворота знака не найдено. Регрессия зелёная: полный прогон 684 теста, layering 47, model_docs
20, ruff/format чисто. Единственное найденное — не дефект, а пробел в покрытии тестами
разработчика (CP-интеграл носа проверялся только на конической форме) — закрыт собственным
тест-файлом QA, поведение кода оказалось корректным и там. **Дефектов: 0 blocker / 0 major /
0 minor.** Тикет принимается.

## Scope

Independent QA pass on `src/rocket_physics/models/aerodynamics/openrocket/normal_force.py`
(commit f15ff7a), per the architecture doc §8 and proposal doc §3.

## Checklist status

- [x] 1. Nose-slope fix — PASS
- [x] 2. Body tube C_Na == 0 — PASS
- [x] 3. Transition sign — PASS
- [x] 4. CP volume integral — nose (multi-shape) — PASS
- [x] 5. CP volume integral — transition (frustum) — PASS
- [x] 6. Fin CP (3.34) closed form — PASS
- [x] 7. Beta extension direction — PASS
- [x] 8. Ma>=1 ModelError boundary — PASS
- [x] 9. Multi-fin interference table — PASS
- [x] 10. K_T(B) fin-body interference + no barrowman import — PASS
- [x] 11. Component sum (3.29) — PASS
- [x] 12. No illegitimate sign flip — PASS (none found)
- [x] 13. Layering — PASS
- [x] 14. Regression (pytest/ruff/model_docs) — PASS
- [x] 15. Scope (git show --stat) — PASS (3 files: notes, module, test; `barrowman.py` untouched)

## Independent verification, item by item

All checks below were performed with a **fresh independent test file**,
`tests/unit/models/aerodynamics/test_qa_rp027_normal_force_independent.py` (23 tests, all green),
deliberately not reusing the developer's own fixture numbers/oracle functions from
`test_openrocket_normal_force.py` (which is itself already a solid, independently-derived test
file — read in full as part of this review; no issues found there either).

### 1. Nose-slope fix

- `base_diameter == reference_diameter` (0.12/0.12) → slope == 2.0 exactly. PASS.
- Own ratio `base_diameter=0.05` vs `reference_diameter=0.09` (reached via a downstream shoulder
  + aft tube, distinct numbers from the architecture doc's own 0.08/0.103 example) →
  `2*(0.05/0.09)**2 = 0.6172839506172839`, matched exactly, and confirmed `!= 2.0`. PASS.
- Confirms the fix is real: the nose slope is genuinely computed from
  `nose.base_diameter`/`reference_diameter` per call, not a hard-wired constant.

### 2. Body tube == 0.0

- `tube.slope.tolist() == [0.0, 0.0, 0.0]` across three Mach values — exact equality, not
  `pytest.approx`. PASS.

### 3. Transition sign

- Own shoulder/boattail pair (0.07→0.14 fore/aft at `d_ref=0.14`) gives `+1.5`/`-1.5` exactly,
  matching `2*((aft/d_ref)**2-(fore/d_ref)**2)` computed independently, with
  `shoulder == -boattail`. PASS.

### 4. CP volume integral — nose, non-conical shapes (the one real gap in the dev's own suite)

The developer's own test file (`test_openrocket_normal_force.py`) constructs **only**
`shape="conical"` noses throughout — it never actually exercises `shapes.enclosed_volume`'s
quadrature path for a non-conical profile, so it could not have caught a bug where `_nose_term`
silently special-cased `conical` and fell back to the old `(2/3)*length` constant for every other
shape. Closed this gap with two shapes that have known closed forms independent of SciPy:

- `ellipsoid`: half-prolate-ellipsoid of revolution has `V = (2/3)*pi*R**2*L` exactly (elementary
  calculus, not quadrature) → `X_B = L - V/A(L) = L/3`. Implementation returned `L/3` to 1e-6 and
  was confirmed `!= (2/3)*L` (the old cone constant) to well outside tolerance. PASS.
- `power` with `n=0.5`: closed form `X_B = L*2n/(2n+1) = L/2`. Implementation matched. PASS.

Both confirm `shapes.enclosed_volume` is genuinely wired in and shape-dependent, not a
conical-only shortcut.

### 5. CP volume integral — transition (frustum)

- Independently integrated the linear radius profile `r(x)=r1+(r2-r1)*x/L` with
  `scipy.integrate.quad` **in the QA test file itself** (no import of
  `normal_force._frustum_volume` or `shapes.py`) and compared to the closed form
  `pi*L/12*(D1**2+D1*D2+D2**2)` used by the module — match to 1e-9. PASS.
- Degenerate case `fore==aft` reduces exactly to the cylinder volume `pi/4*D**2*L`. PASS.
- Cross-checked the module's own transition *station* output end-to-end against this independent
  numeric volume via the public API (`normal_force_coefficients`) — match to 1e-6. PASS.

### 6. Fin CP (3.34)

- Fresh numeric example (`root_chord=0.2, tip_chord=0.08, sweep=0.1`) gives `0.08` m exactly by
  both (3.34)'s own algebraic form and the classical Barrowman closed form
  (`X_r*(Cr+2Ct)/(3*(Cr+Ct)) + (1/6)*[Cr+Ct-Cr*Ct/(Cr+Ct)]`), matching to 1e-12, and the module's
  returned fin station matched `station + 0.08` to 1e-9. Confirms the proposal doc's claim
  ("for a trapezoidal fin it reproduces Barrowman exactly") independently, with new numbers, not
  just trusting the dev's own algebraic-identity test (which is also correct, re-derived by hand
  separately and confirmed). PASS.

### 7. Beta extension — the headline claim

- **Direction, analytically**: `(C_Na)_1 = K / (1 + sqrt(1 + (beta*c)^2))`, `K, c > 0` constants
  of the geometry. `beta = sqrt(1-Ma^2)` strictly decreases as `Ma` increases from 0 → the
  bracketed term strictly decreases → the denominator strictly decreases → the slope **strictly
  increases** with Mach. Matches the module's own behavior.
- **Numerically**, using a fin geometry with nonzero sweep (`sweep_length=0.07`, count=4 — the
  dev's own fixtures all used `sweep_length=0.0`) across `Ma = [0.0, 0.3, 0.6, 0.85, 0.999]`: fin
  slope strictly monotonically increasing at every step (`np.diff(...) > 0` everywhere), and the
  relative change from `Ma=0` to `Ma=0.999` is well above 5% — genuinely different, not a silent
  `beta=1` no-op. PASS.
- `beta=1` (Ma=0) case independently re-derived from (3.37)-(3.40) with fresh numbers (nonzero
  sweep, 4 fins) and matched the module's output to 1e-6. PASS.

### 8. Ma>=1 ModelError boundary

- `Ma = 1.0` exactly → accepted, finite result (beta=0 exactly, no singularity). PASS.
- `Ma = 0.999` → accepted, finite. PASS.
- `Ma = 1.0 + 1e-9` (as close to the boundary as float precision allows, strictly above) →
  raises `ModelError`. Confirms the module draws the line at the *exact* mathematical boundary
  (`> 1.0` strictly), not the ticket's looser phrasing, matching `rp027-notes.md`'s own stated
  judgment call. PASS.

### 9. Multi-fin interference table

- All six required buckets (N=4..9) independently re-derived and matched to 1e-6:
  `1.000/0.948/0.913/0.854/0.810/0.750`. PASS.

### 10. K_T(B) fin-body interference

- Own hand-computed case: `r_t=0.08, s=0.24` → `K_T(B) = 1 + 0.08/0.32 = 1.25` exactly. Isolated
  from every other factor in (3.40)/(3.53)/(3.54) by recomputing the fin slope with `k_tb` forced
  to `1.0` and taking the ratio — matched `1.25` to 1e-6. PASS.
- `ast`-based import check (not a text grep, immune to the string "barrowman" appearing only in a
  comment) confirms `normal_force.py` imports nothing containing `"barrowman"`. Independently
  confirmed by direct `grep -n "^import\|^from"` on the file (manual, see below): only
  `__future__`, `math`, `dataclasses`, `numpy`, `config.geometry`, `errors`, and
  `openrocket.shapes` are imported. PASS.
- `K_T(B)`'s formula also matches `barrowman.py`'s own `1.0 + r_t/(s+r_t)` (`_K_fb`, line 95)
  bit-for-bit in form, even though not imported — consistent with the proposal doc's own note
  ("already in the project's code, verbatim").

### 11. Component sum (3.29)

- Fresh multi-component geometry (nose + shoulder transition + 4 fins with sweep, numbers never
  appearing elsewhere in either test file) hand-computed via independent oracles (conical-closed
  -form nose volume, `scipy.integrate.quad` transition volume, re-derived fin slope/CP) — total
  slope and `x_cp` both matched the module's `breakdown.c_z_alpha`/`breakdown.x_cp` to 1e-6. PASS.

### 12. No sign flip

- `grep`'d the module for `-1\s*\*|(-1)|= *-|-= |slope = -|station = -|-slope|-station` — zero
  hits in actual code (only prose mentions of "sign" in docstrings/comments). The boattail's
  negative `C_Na` is the physics (3.19 signed form), not a code-level negation — there is no
  `-1 *` or unary minus applied anywhere to a slope or station value. PASS, nothing to justify.

### 13. Layering

`uv run pytest tests/test_layering.py -q` → `47 passed`. Module's own imports (manually
re-confirmed, see item 10) are `config.geometry` (L0), `errors`, `openrocket.shapes` (sideways
L1), `numpy`, `math`, `dataclasses`, `__future__` — no upward import.

### 14. Regression

- `uv run pytest tests/test_layering.py -q` → `47 passed`.
- `uv run ruff check .` → `All checks passed!` (after fixing one unused import this QA pass
  introduced in its own new test file — not a defect in the shipped code).
- `uv run ruff format --check .` → clean after reformatting this QA pass's own new test file
  (again, QA-side, not shipped code).
- `uv run pytest tests/test_model_docs.py -q` → `20 passed`.
- `uv run pytest -q` (full suite, background) → **684 passed** in ~12s. Zero failures, zero
  skips, zero errors.
- `uv run pytest tests/unit/models/aerodynamics/test_qa_rp027_normal_force_independent.py -q`
  (this QA pass's own 23-test independent file) → **23 passed**.

### 15. Scope

`git show --stat f15ff7a` — exactly three files touched: `dev/docs/rp027-notes.md`,
`src/.../openrocket/normal_force.py`, `tests/.../test_openrocket_normal_force.py`. No other file
in the repo changed by this commit. `barrowman.py` confirmed untouched (not in the diff, and not
imported per item 10).

## Defects found

**None.** Zero blocker / zero major / zero minor defects against
`normal_force.py` as landed in f15ff7a.

The only gap identified — the developer's own test suite exercising CP volume integration
exclusively through `shape="conical"` noses, never a non-conical shape — was a **test-coverage
gap, not an implementation defect**: independently constructing `ellipsoid` and `power` noses and
checking against textbook closed forms (not the module's own code, not SciPy) confirmed the
implementation is already correct and shape-dependent for every profile checked. Recorded here so
a future ticket touching `shapes.py`/`normal_force.py` interaction has an explicit non-conical
regression guard; not severe enough to block this ticket (the behavior itself is correct, only
the dev's own test coverage had a blind spot there — now closed by this QA pass's test file).


