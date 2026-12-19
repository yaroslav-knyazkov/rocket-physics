# QA Report — RP-023 (transitions.py: shoulder/boattail pressure drag build-up)

## Кратко (RU)

Проверка RP-023 (`transitions.py`, commit `5846d54`) пройдена полностью: 0 blocker, 0 major, 0 minor
дефектов. Все 10 пунктов задания подтверждены независимым пересчётом (своим кодом, не кодом
разработчика): формула fineness для shoulder (`length/(aft-fore)`, а не `length/aft`), фактор 0.82
только для ogive (`0.72*(p-0.5)**2+0.82`, подтверждено с точностью до машинного эпсилон), один и тот же
transonic-bridge `nose_wave.py` используется для shoulder без сокращений, boattail-ветка (3.88) —
все точки разрыва `gamma=0.5/1/2/3/3.5` дают правильные `f(gamma)`, граница `gamma>=3` отдаёт точный
`0.0` (не крошечный остаток), `A_base` — действительно аннулюс, обе защиты `ModelError` (нулевая длина
shoulder, равные диаметры) сработали на схемно-легальной вырожденной геометрии (подтверждено через
реальные поля `mid_transition`/`tail_transition`, а не только свободностоящий `Transition`), цитата
proposal-doc строк 464-465 действительно подтверждает решение `joint_angle_deg=0.0`. Пункт 8
(boattail-предупреждение на supersonic) — явный ответ: boattail **никогда** не поднимает флаг
(всегда `False`), это намеренное и документированное решение (architecture doc §7.4/«Supersonic
validity flag», имя поля `supersonic_shoulder_extrapolation` — буквально только для shoulder), а не
упущение; независимо подтверждено прогоном. Полный прогон 611/611, ruff check/format, test_model_docs,
test_layering — все зелёные. `config/geometry.py` не тронут, изменены только три заявленных файла.
Два мелких замечания к покрытию тестами разработчика (не дефекты поведения, см. "Coverage notes").

## Scope

Commit under test: `5846d54` — "RP-023: transitions -- shoulder and boattail pressure drag".
Files changed (confirmed via `git show --stat`): `dev/docs/rp023-notes.md`,
`src/rocket_physics/models/aerodynamics/openrocket/transitions.py`,
`tests/unit/models/aerodynamics/test_openrocket_transitions.py`. `config/geometry.py` NOT touched
(item 10, confirmed — matches the notes' explicit claim that the joint-angle resolution deliberately
avoided a schema change).

## 1. Shoulder route correctness — PASS

Independent script called `transition_pressure_cd` for a conical shoulder
(`fore=0.08, aft=0.12, length=0.1`) and separately called `nose_pressure_cd("conical", 0.0,
length/(aft-fore), 0.0, mach)` by hand, rescaled to `pi/4*(aft**2-fore**2)/reference_area`.
Max abs diff vs manual: **0.0** (exact match, 11-point Mach grid from 0.3 to 3.0).

Confirmed the fineness formula really is the diameter *difference* form: recomputing with the
wrong convention (`length/aft_diameter`) produced a **materially different** curve (max abs diff
0.443 vs the real output) — the implementation is not accidentally using the wrong formula and
getting a coincidentally-close answer.

## 2. Ogive-only 0.82 factor for a transition — PASS

Built an ogive shoulder and a conical shoulder at identical `(length=0.15, fore=0.08, aft=0.12,
shape_parameter=0.3)`. `cd_ogive / cd_conical` is constant `0.8488` across the full Mach grid,
matching `0.72*(0.3-0.5)**2+0.82 = 0.8488` to `1.1e-16` (float noise only). Confirms the 0.82-family
factor is applied uniformly across Mach (it multiplies the whole conical curve, not just a
subsonic point) and only for `shape=="ogive"`.

## 3. Supersonic bridge reuse — PASS

Compared `transition_pressure_cd` against a direct `nose_pressure_cd` call at
`mach=[1.0, 1.05, 1.1, 1.2, 1.29, 1.3, 1.5]` (straddling the `[1.0,1.3)` bridge and the `(B.4)`
boundary at 1.3). Max abs diff: **0.0**. There is no separate/shortcut supersonic code path inside
`transitions.py` for the shoulder route — it is a direct, unmodified call into `nose_wave.py`, so
the bridge is literally the same code, not merely numerically similar.

## 4. Boattail route correctness — PASS

Hand-built boattail transitions at `gamma = 0.5, 1.0, 2.0, 3.0, 3.5` (via
`length = gamma*(fore-aft)`) and compared against `f(gamma)*base_cd_component(mach)*A_base/S_ref`
computed independently:

| gamma | f(gamma) expected | which branch owns it | result |
|---|---|---|---|
| 0.5 | 1.0 | `gamma < 1` | match (diff 0.0) |
| 1.0 | 1.0 | `1 <= gamma < 3` branch (`(3-1)/2=1.0`), continuous with the `<1` branch at this point | match (diff 0.0) |
| 2.0 | 0.5 | `(3-gamma)/2` | match (diff 0.0) |
| 3.0 | 0.0 | the `>= 3` branch (code's `at_or_above_upper`), not the coincidentally-also-zero `(3-gamma)/2` branch | match (diff 0.0) |
| 3.5 | 0.0 | `>= 3` | match, **and** `np.all(cd == 0.0)` confirmed exactly (not a tiny float leftover) |

`A_base` confirmed to be the annulus `pi/4*(fore**2-aft**2)` (matches architecture §7.4's resolved
reading, not the aft-disk alternative). `base_cd_component` import confirmed sideways via
`grep`/direct read of `transitions.py` line 72:
`from rocket_physics.models.aerodynamics.openrocket.base import base_cd_component`.

## 5. Dispatch correctness — PASS

Shoulder transition (`fore=0.08,aft=0.12`) produced a nose-cone-shaped Cd curve (values in the
~0.04-0.17 range, varying non-monotonically with Mach the way the conical pressure-drag curve
does); boattail transition (`fore=0.12,aft=0.08`) produced a base-drag-shaped curve (smoothly
decreasing with Mach, magnitude ~0.01-0.03, matching `base_cd_component`'s own shape). Each route's
output was independently checked against its own correct formula in items 1 and 4 above, not just
"produces some number."

## 6. ModelError guards — PASS, confirmed schema-legal via the real fields

Verified `VehicleGeometry`'s own validators (`config/geometry.py` lines 93-254) genuinely permit
both degenerate cases:

- `Transition.length` is `ge=0.0` (vs `NoseCone.length`'s `gt=0.0`) — a `length=0.0` shoulder is
  schema-legal.
- Neither `Transition`'s own field validators nor `VehicleGeometry._check_transition_continuity`
  forbid `fore_diameter == aft_diameter` — for `mid_transition` this requires `aft_tube` diameter
  (if present) to match `mid_transition.aft_diameter`, which is trivially satisfiable with an equal
  pair; for `tail_transition` there is no such coupling at all (only a forward-facing-step check
  against the *preceding* component).

Built both cases as *actual* `mid_transition`/`tail_transition` fields on a real `VehicleGeometry`
(not just a freestanding `Transition`, which the developer's own tests use — see Coverage notes)
and confirmed each raises `ModelError`, not `ZeroDivisionError`/`RuntimeWarning`/silent `nan`:

- zero-length shoulder via `mid_transition`: raised `ModelError` ("...giving fineness=0.0...").
- equal-diameter via `mid_transition` (with a matching `aft_tube`): raised `ModelError`.
- equal-diameter via `tail_transition` (no `aft_tube` coupling at all): raised `ModelError`.

## 7. `joint_angle_deg=0.0` citation — PASS, quote genuinely supports the claim

Read `openrocket-aero-proposal.md` lines 464-465 directly: *"The non-smooth joint at the start of a
shoulder is explicitly ignored, since it raises pressure and so cannot cause separation."* This
does say the joint is ignored for a shoulder. `Transition` has no `joint_angle_deg` field at all
(confirmed in `config/geometry.py`), and passing `joint_angle_deg=0.0` into `nose_pressure_cd` makes
(3.86)'s joint term `0.8*sin(0)**2 == 0` exactly — a faithful mechanical realization of "ignored"
given the reused function's existing parameter, not a reinterpretation of the quote. The citation is
load-bearing and correctly applied.

## 8. Warning-flag behavior — PASS; explicit finding on the boattail question

- Shoulder, all-subsonic Mach (`[0.3,0.6,0.9]`): `warning=False`.
- Shoulder, Mach array including `1.5`: `warning=True`.
- Shoulder, Mach exactly `1.0` (boundary, strict `>` in the source): `warning=False` — matches the
  source's `np.any(mach_a > 1.0)` (strict inequality, `Ma==1.0` itself does not trigger it).
- Boattail, Mach array including `1.5`: `warning=False`.
- Boattail, all-subsonic Mach: `warning=False`.

**Direct answer to the specifically-flagged question:** this implementation does **not** flag
boattails at `Ma>1` — `_boattail_pressure_cd` always returns `False` unconditionally, regardless of
the Mach array passed. This was checked against the architecture doc rather than assumed correct:
architecture §7.4's own "Supersonic validity flag" section names the returned value
`supersonic_shoulder_extrapolation` (scoped to shoulder by its own name), and the design-decision
table at architecture doc line 1233 says "The supersonic-shoulder caveat is a returned flag on
`DragBreakdown`" (singular, shoulder-specific) — there is no boattail-specific flag requirement
anywhere in the architecture doc's §7.4. The proposal doc's background sentence "[boattail's] same
equation is used supersonically with a warning, even though expansion fans, not shocks, govern
there" (proposal §4.2) describes OpenRocket's own narrative justification for not restricting the
boattail formula's domain, not a second return-value requirement for this port's API — the
architecture doc, which is the actual spec for `transition_pressure_cd`'s signature, settled on one
flag, shoulder-only. Conclusion: **not a defect** — the implementation matches the authoritative
spec; flagged here only because the ticket explicitly asked to check rather than assume.

## 9. Regression — PASS

- `uv run pytest` (full suite): **611 passed** (matches the commit message's own claim exactly).
- `uv run ruff check .`: All checks passed.
- `uv run ruff format --check .`: 161 files already formatted.
- `uv run pytest tests/test_model_docs.py tests/test_layering.py`: 67 passed.

## 10. Scope — PASS

`git show --stat 5846d54`: only `dev/docs/rp023-notes.md`,
`src/rocket_physics/models/aerodynamics/openrocket/transitions.py`, and
`tests/unit/models/aerodynamics/test_openrocket_transitions.py` changed. `config/geometry.py`
untouched, confirming the notes' claim that no `joint_angle_deg` field was added to `Transition`.

## Coverage notes (not defects — observations for the record)

1. The developer's own `ModelError` tests (`test_shoulder_with_zero_length_...`,
   `test_degenerate_equal_diameter_transition_...`) construct a freestanding `Transition` and pass
   it directly as the function's `transition` argument, without also embedding it as the
   geometry's real `mid_transition`/`tail_transition` field. That means the developer's own suite
   does not, by itself, prove these shapes pass `VehicleGeometry`'s real continuity validators —
   it only proves `transition_pressure_cd` handles a `Transition` object with those values when
   given directly. QA closed this gap independently (item 6 above, built through the real fields).
   Recommend a future small addition that validates the degenerate `Transition` through an actual
   `mid_transition`/`tail_transition` slot, to make the "schema-legal" claim self-evidently checked
   in the suite itself rather than only in the module docstring's prose.
2. `test_boattail_whole_term_is_exactly_zero_above_gamma_three` passes a Mach array that includes
   supersonic values (`1.5`, `3.0`) but discards the returned warning flag (`_`). No test in the
   suite asserts "`warning is False`" for a boattail specifically at `Ma>1` (only implicitly, via
   this discarded value). QA confirmed this behaviorally (item 8), but recommend adding an explicit
   assertion so a future regression (e.g. someone copy-pasting the shoulder's `np.any(mach_a>1.0)`
   check into the boattail branch) is caught by the suite itself, not only by manual QA.

Neither note blocks acceptance; both are suggestions for the developer/QA backlog, not required
rework for this ticket.

## Verdict

**PASS.** 0 blocker, 0 major, 0 minor defects. All 10 checklist items independently confirmed by
QA's own calculations against the architecture/proposal docs and the real `config/geometry.py`
validators, not by trusting the developer's notes or tests. Full regression green. Ticket is
suitable for merge from a QA standpoint.
