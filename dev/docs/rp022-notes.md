## Кратко (RU)

Заметки для RP-023 (transitions.py, следующий тикет той же волны), который напрямую переиспользует
машинерию RP-022. Главное: `nose_pressure_cd(shape, parameter, fineness, joint_angle_deg, mach)` —
**готовая к прямому переиспользованию** функция без обёртки: для shoulder-транзишена (`aft_diameter
> fore_diameter`) достаточно передать транзишена собственные `shape`/`shape_parameter`, собственную
`fineness = length / (aft_diameter - fore_diameter)` и получившийся массив умножить на площадь
кольца `pi/4*(d_aft^2 - d_fore^2)` — НЕ на площадь носового конуса. **Важная яма**: у `Transition`
(в `config/geometry.py`) нет поля `joint_angle_deg` (оно есть только у `NoseCone`) — RP-023 должен
сам решить, что передавать в `nose_pressure_cd`'s пятый позиционный... четвёртый аргумент
(`joint_angle_deg`): вероятно `0.0` с явным комментарием почему, либо `decision_required`
архитектору, если тезис подразумевает иное. Самое нетривиальное решение этого тикета — трактовка
"transonic method at Ma=0.8" для (3.87) конического режима: это НЕ экстраполяция узкой
полиномиальной "бриджевой" кривой [1.0, 1.3] назад к 0.8 (даёт нефизичный отрицательный C_D и
огромный отрицательный показатель степени — проверено численно), а обобщённая формула (B.4) через
`beta = sqrt(|Ma^2-1|)` (та же величина, что `flow.py`'s `FlowReference.beta`, eq 3.13),
вычисленная прямо в точке Ma=0.8. Подробности и альтернатива, которая была опробована и отбракована
— ниже, в английской части.

**Пост-ревью исправление**: автоматический `code-review` нашёл реальный баг — старая проверка
`abs(target) < _MIN_FIT_TARGET` ловила только цель around нуля, но не цель с явным отрицательным
знаком (большой `joint_angle_deg` на тонком конусе), и в этом случае `coefficient * Ma**exponent`
расходился в `-inf` при `Ma=0.0` вместо исключения. Исправлено (условие `target <= _MIN_FIT_TARGET`,
покрывает оба случая), добавлен regression-тест, воспроизводящий находку ревью буквально. Отдельно
применена ленивая версия `_blend_nodes` (вторая находка ревью, эффективность): теперь вычисляются
только 1-2 реально нужных узла блендинга, а не все 3-5 — поведенческий регресс не вносит, покрыт
существующими breakpoint-тестами.

---

Notes for whoever implements RP-023 (`transitions.py`, same wave, `depends_on: [RP-017, RP-022]`)
consuming `nose_wave.py`/`stoney_data.py`/`stagnation.py`.

### `nose_pressure_cd` is directly reusable for a shoulder transition — no wrapper needed

Per the architecture doc (§7.4) and `task-openrocket-aero.md`'s RP-023 entry: a shoulder
transition (`aft_diameter > fore_diameter`) runs the *whole* nose-cone machinery of §7.3, selected
by the transition's own `shape`/`shape_parameter`, with its own fineness ratio `f = length /
(aft_diameter - fore_diameter)` (note: the denominator is the diameter *difference*, not
`aft_diameter` itself — do not reuse `NoseCone`'s `length/base_diameter` fineness formula
verbatim), and referenced to the **area difference** `pi/4 * (aft_diameter**2 -
fore_diameter**2)` (not the nose's own frontal area `pi/4 * base_diameter**2` this ticket's
`nose_pressure_cd` is referenced to — RP-023 does that area rescale itself, the same way RP-028
will do it for the whole stage).

Call shape:

```python
cd_frontal = nose_pressure_cd(
    transition.shape, transition.shape_parameter, fineness, joint_angle_deg, mach
)
cd_pressure = cd_frontal * math.pi / 4.0 * (transition.aft_diameter**2 - transition.fore_diameter**2) / geometry.reference_area
```

No thin wrapper is needed around `nose_pressure_cd` itself — it already takes exactly the four
shape-describing scalars plus `mach`, none of which assume a `NoseCone` object specifically.

### The missing `joint_angle_deg` — a real gap, not an oversight to paper over

`config/geometry.py`'s `Transition` model has **no `joint_angle_deg` field** (only `NoseCone`
does). `nose_pressure_cd`'s signature requires one (it feeds (3.86)'s `C_D,M=0` term, consulted
for `conical`/`ogive` and, through them, the `n=1`/`k=0` endpoints of `power`/`parabolic`). RP-023
must decide what to pass:

- **`0.0`** (a smooth tangential joint) is the simplest choice and matches `NoseCone`'s own
  default — but a shoulder transition's upstream joint is a different physical joint than a
  nose's joint to its own body tube, and the thesis does not say whether (3.86) even applies to a
  shoulder the same way.
- Add a `joint_angle_deg` field to `Transition` mirroring `NoseCone`'s — a schema change, which
  this developer role cannot make unilaterally (§ "Decision points" in this project's own
  `CLAUDE.md`: a missing architectural decision is a `decision_required`, not something to invent
  silently).

This was **not** resolved in this ticket (out of RP-022's own module boundary) — flagging it here
so RP-023 raises it explicitly rather than discovering it mid-implementation.

### The `Ma=0.8` judgment call — read `nose_wave.py`'s own module docstring first

The ticket's own ambiguous instruction ("(3.87) fitted to match the transonic method at Ma=0.8,
not Ma=1") was resolved by generalizing (B.4) itself via `beta = sqrt(|Ma**2 - 1|)` — the exact
quantity `flow.py`'s `FlowReference.beta` already computes for this stage (eq 3.13) — and
evaluating that generalized closed form (plus its analytic derivative) at `Ma=0.8` directly, as
the fit target for (3.87)'s `a*Ma**b` power law. This was **not** the first thing tried: extending
the `[1.0, 1.3]` quadratic bridge polynomial backward to `Ma=0.8` was tried first and produces a
genuinely unphysical result (a negative fitted `C_D` and a large negative exponent `b`, confirmed
by hand calculation for `fineness=3.0`) because that polynomial's curvature is tuned to match the
steep (B.5) derivative at `Ma=1` and swings wildly only `0.2` outside its own fitting interval.
The `beta`-based reading is smooth, positive, and well-conditioned across every fineness/joint
angle this ticket's test suite exercises (one documented exception: an unusually large
`joint_angle_deg` on a very slender nose can push the fit target to ~0, which raises `ModelError`
rather than dividing by it — see `_conical_pressure_cd`'s own guard).

**Relevance to RP-023**: if the thesis's shoulder treatment ever needs this same `Ma=0.8` logic
re-derived independently (it should not — it is meant to be reused via `nose_pressure_cd` as-is),
do not re-attempt the bridge-extrapolation reading; it has already been tried and rejected here.

### The `power`/`parabolic`/`haack` parameter blend

Implemented as whole-curve blending (`_blend_nodes` in `nose_wave.py`): each breakpoint's "node"
is a full, already-fineness-and-Mach-dependent `C_D` curve (either a Stoney table run through
(B.9), the plain `stagnation_cd(mach)`, or the full `_conical_pressure_cd` curve), and the blend
is a plain piecewise-linear interpolation **of those curves**, not of the raw `C_3` values before
(B.9). `_blend_nodes` takes a tuple of zero-arg callables (`Callable[[], np.ndarray]`), one per
breakpoint, and evaluates **only the (at most two) bracketing nodes** around the actual
`parameter` -- not every node on every call (post-review fix, see "Code-review follow-up" below).
This matters if RP-023 (or any later ticket) ever needs to blend across a different set of nodes:
reuse `_blend_nodes` (currently private to `nose_wave.py`; promote it to the public surface if a
second caller needs it rather than copy-pasting the loop), passing lambdas, not precomputed
arrays, so the laziness carries over.

### Code-review follow-up (addressed in this same ticket, before handoff)

An automated `code-review` pass over this ticket's diff found three things, two addressed here:

1. **Real bug, fixed.** `_conical_pressure_cd`'s (3.87) fit-target guard only checked `abs(target)
   < _MIN_FIT_TARGET` -- it caught a target collapsing to ~0 but not a target that is clearly
   *negative* (a sizeable, not just borderline, `joint_angle_deg` relative to the nose's
   fineness). A negative target flips the fitted exponent negative too, and `coefficient *
   mach_a**exponent` then diverges to `-inf` at `Ma=0.0` -- an ordinary input, never discarded by
   any `np.where` branch -- instead of raising. Fixed by widening the guard to `target <=
   _MIN_FIT_TARGET` (covers near-zero **and** negative; `fit_deriv` is always strictly positive
   for `Ma=0.8 < 1`, so `target <= 0` is exactly the condition under which the fitted exponent is
   non-positive). Regression test:
   `test_conical_raises_model_error_rather_than_diverging_when_the_fit_target_is_negative`,
   reproducing the review's own repro case (`fineness=3.0, joint_angle_deg=60.0`) and confirmed
   red before the fix, green after.
2. **Efficiency, fixed.** `_power_pressure_cd`/`_parabolic_pressure_cd`/`_haack_pressure_cd`
   previously built all 3-5 node curves eagerly on every call, discarding most of them. Reworked
   `_blend_nodes` to take lazy callables and only invoke the bracketing one(s) -- a
   behavior-preserving refactor (no new test written for the laziness itself, per the `tdd`
   skill's own "refactoring is not part of the loop" / "don't test implementation details"
   guidance; the existing breakpoint-exactness and interior-blend tests already cover the
   observable behavior and all stayed green).
3. **Documentation-only, not actioned.** `stoney_data.py`'s `c3_at(table, mach)` signature and
   `nose_wave.py` owning the shape-to-table/blend mapping deviate from
   `architecture-openrocket-aero.md` §5.2's own sketch (`c3_at(shape, parameter, mach)` living in
   `stoney_data.py`). This was a deliberate choice already recorded above ("stoney_data.py" bullet
   under "Where things live") and in this ticket's own module docstrings -- the ticket text given
   to this developer explicitly specified the signature actually implemented, overriding the
   architecture sketch. No code change; noted here so the deviation is visible from one place
   without re-deriving it from the review output.

### Where things live

- `src/rocket_physics/models/aerodynamics/openrocket/stagnation.py` — `stagnation_pressure_ratio`,
  `stagnation_cd`, (B.1)/(B.2). No project imports.
- `src/rocket_physics/models/aerodynamics/openrocket/stoney_data.py` — the nine `C_3` table
  constants (verbatim literals) and `c3_at(table, mach)` (piecewise-linear, zero-below-first,
  flat-above-last). No shape-to-table mapping lives here — that is `nose_wave.py`'s job.
- `src/rocket_physics/models/aerodynamics/openrocket/nose_wave.py` — `nose_pressure_cd(shape,
  parameter, fineness, joint_angle_deg, mach)`, the public entry point; every other name in this
  module is a private (`_`-prefixed) helper, including `_blend_nodes` noted above.
- `tests/unit/models/aerodynamics/test_openrocket_{stagnation,stoney_data,nose_wave}.py` — one
  test file per module, following this ticket's existing sibling tests' own convention of
  hand-computed/standalone-recomputed expected values (not derived by calling the implementation).
- `src/rocket_physics/models/aerodynamics/openrocket/__init__.py` — re-exports
  `stagnation_pressure_ratio`/`stagnation_cd`/`c3_at`/`stoney_data`/`nose_pressure_cd` alongside
  the existing RP-018/RP-020/RP-021 names.

### `nose_pressure_cd`'s own area convention — repeat this in RP-023, do not assume it

`nose_pressure_cd`'s return value is referenced to the **nose's own frontal area**
(`pi/4 * base_diameter**2`), never `S_ref`. For a shoulder transition this is almost certainly the
*wrong* area to rescale by in the end (§7.4: the area difference, not the nose's own frontal
area) -- RP-023's own call site must apply its own area conversion, not reuse `base_diameter`
from a `NoseCone` that may not even exist upstream of a mid-body transition. This is exactly the
kind of area bookkeeping bug `nose_wave.py`'s own module docstring already flags; repeating the
warning here because RP-023 is the first real consumer of a `nose_pressure_cd` result whose
natural reference area is genuinely different from frontal.

### No `Implements:` docstring lines added

Same decision as RP-018/RP-020/RP-021 (`dev/docs/rp018-notes.md`'s own "`Implements:` decision"
section): the matching `.tex` edits are RP-032's job. `tests/test_model_docs.py`'s real-tree guard
stays green because no `Implements: eq:...` line was added anywhere in this ticket's three new
modules.
