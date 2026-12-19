## Кратко (RU)

Заметки для RP-028 (сборка drag build-up), который должен вызывать `transition_pressure_cd` для
`mid_transition` и `tail_transition` отдельно (транзишен может отсутствовать — оба поля
`Optional`). Главное: функция — чистая `(transition, geometry, mach) -> (cd_array, bool)`;
`bool` — это supersonic-shoulder-warning флаг (`True`, если это shoulder-транзишен И хотя бы одно
значение Mach > 1.0), для boattail всегда `False`. RP-028 должен объединять флаги с ДВУХ
транзишенов через логическое "или" и, если хотя бы один `True`, добавить ОДНУ строку-предупреждение
в `DragBreakdown.warnings`. Решение по `joint_angle_deg=0.0` для shoulder — зафиксировано
текстом тезиса/proposal doc, не домысел. Гамма-граница `gamma>=3` обрабатывается с допуском
плавающей точки (`_GAMMA_UPPER_RTOL=1e-9`), так что геометрия, построенная ровно на границе,
даёт точный `0.0`, а не крошечный остаток.

**Пост-ревью исправление**: автоматический `code-review` нашёл два реальных бага — вырожденная,
но схемно легальная геометрия (`length=0.0` у shoulder-транзишена, или `fore_diameter ==
aft_diameter` у любого транзишена) падала с необработанным `ZeroDivisionError` вместо громкого
`ModelError`. Оба случая теперь явно проверяются и бросают `ModelError` до деления — см. секцию
"Degenerate geometry" ниже; RP-028 должен быть готов, что `transition_pressure_cd` может бросить
`ModelError` на такой геометрии, так же как `base.py`'s `base_cd`/`base_step_cd` уже делают для
своих собственных вырожденных случаев.

---

Notes for whoever implements RP-028 (drag build-up assembly), consuming this ticket's
`transition_pressure_cd`.

### Call shape

```python
from rocket_physics.models.aerodynamics.openrocket.transitions import transition_pressure_cd

mid_cd, mid_warning = (
    transition_pressure_cd(geometry.mid_transition, geometry, mach)
    if geometry.mid_transition is not None
    else (np.zeros_like(mach), False)
)
tail_cd, tail_warning = (
    transition_pressure_cd(geometry.tail_transition, geometry, mach)
    if geometry.tail_transition is not None
    else (np.zeros_like(mach), False)
)
total_transition_cd = mid_cd + tail_cd
any_supersonic_shoulder_warning = mid_warning or tail_warning
```

Both `VehicleGeometry.mid_transition` and `.tail_transition` are `Transition | None` --
`transition_pressure_cd` itself has no opinion on "missing" and must not be called with `None`
(it dereferences `transition.aft_diameter`/`.fore_diameter` unconditionally). The caller (RP-028)
owns the "is there a transition at all" branch, the same way `base.py`'s own `base_cd`/
`base_step_cd` leave the burning/coasting switch to their caller.

### Merging the two warning flags into `DragBreakdown.warnings`

`transition_pressure_cd` returns a single `bool` per transition, not a message string -- RP-028
decides the wording. Suggested pattern, matching architecture §7.1's `DragBreakdown.warnings:
tuple[str, ...]`:

```python
warnings: list[str] = []
if mid_warning or tail_warning:
    warnings.append(
        "supersonic shoulder transition: pressure-drag estimate extrapolates the thesis's "
        "own subsonic-only shoulder assumption past Ma=1 (no comprehensive supersonic data "
        "set exists for this case)."
    )
```

One warning string total is enough even if *both* `mid_transition` and `tail_transition` are
supersonic shoulders simultaneously -- the architecture doc's own framing is "a run-level
validity flag", not a per-component one. If RP-028's own spec later wants to name *which*
transition triggered it, that is a wording decision for RP-028, not something this ticket's
return shape blocks (the two booleans are already available separately, before being OR'd).

### Dispatch, area conventions, boattail's "no A_boattail" collapse

- Dispatch is `aft_diameter > fore_diameter` -> shoulder, else -> boattail, with one guard ahead
  of that comparison: an exactly-equal pair raises `ModelError` immediately (see "Degenerate
  geometry" below) rather than falling through to either route.
- Shoulder: `fineness = length / (aft_diameter - fore_diameter)` (diameter *difference*, not
  `aft_diameter` alone), `joint_angle_deg` passed as `0.0` always (module docstring explains why
  this is textually confirmed, not a stand-in for a missing `Transition` field), result rescaled
  to the **area difference** `pi/4 * (aft_diameter**2 - fore_diameter**2)`, then to `S_ref`.
- Boattail: `gamma = length / (fore_diameter - aft_diameter)`, `(3.88)`'s piecewise `f(gamma)`,
  `C_D,base` from `base.py`'s `base_cd_component(mach)` (same function `base_cd`/`base_step_cd`
  use), result already in the *collapsed* form -- `f(gamma) * C_D,base * A_base / S_ref` -- with
  `A_base = pi/4 * (fore_diameter**2 - aft_diameter**2)`, the annulus. `A_boattail` never appears
  anywhere in this module; it cancels out of the ratio algebraically (module docstring explains
  this at length specifically so a future reader does not "fix" it back in incorrectly).
- `transition_pressure_cd`'s return is **already rescaled to `geometry.reference_area`** -- do
  not rescale it again in RP-028's assembly, same convention as `friction_cd`/`base_cd`.

### Degenerate geometry: `ModelError`, not an unguarded crash

Two schema-legal but physically-degenerate `Transition` shapes both raise `ModelError` now
(post-review fix, see "Пост-ревью исправление" above) instead of propagating a raw
`ZeroDivisionError` up through `nose_wave.py`/this module's own arithmetic:

1. **`fore_diameter == aft_diameter`** (within `_DIAMETER_EQUALITY_RTOL=1e-9`, representation
   slop only): neither a shoulder nor a boattail -- both (3.86)-(3.88)'s own ratios divide by
   the diameter difference, which is exactly zero here. Caught in `transition_pressure_cd`
   itself, before the shoulder/boattail dispatch.
2. **A zero-length shoulder** (`length=0.0`, legal because `Transition.length` is `ge=0.0`,
   unlike `NoseCone.length`'s `gt=0.0`): gives `fineness=0.0`, which `nose_pressure_cd`'s own
   formulas cannot evaluate. Caught in `_shoulder_pressure_cd` itself, before calling
   `nose_pressure_cd`.

RP-028 should treat a `ModelError` from `transition_pressure_cd` the same way it already must
treat one from `base_cd`/`base_step_cd` -- let it propagate (a build error, not something to
catch and paper over at the assembly layer).

### What was NOT done here (explicitly out of this ticket's scope)

- `config/geometry.py` was not touched. No `joint_angle_deg` field was added to `Transition` --
  resolved without a schema change, per this ticket's own instructions.
- No `Implements:` docstring lines were added (same decision as RP-018/RP-020/RP-021/RP-022 --
  the matching `.tex` edits are RP-032's job).
- `transitions.py` is not re-exported from `models/aerodynamics/openrocket/__init__.py` --
  same precedent as RP-025's `base.py`, which is also only imported directly by its sideways
  consumers, not via the package `__init__`. RP-028 should import
  `from rocket_physics.models.aerodynamics.openrocket.transitions import transition_pressure_cd`
  directly.
