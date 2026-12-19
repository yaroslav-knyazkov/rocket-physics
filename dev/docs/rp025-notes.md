# RP-025 notes — base drag and inter-component annulus steps

## Кратко (RU)

- Новый модуль `models/aerodynamics/openrocket/base.py` (L1): три публичные функции.
- `base_cd_component(mach)` — чистая функция (3.94), её импортирует СБОКУ следующий тикет
  RP-023 (`transitions.py`) для боттейл-члена. Сигнатура зафиксирована, менять нельзя без
  координации.
- `base_cd(...)` — терминальный базовый дрег (полный диск минус площадь сопла мотора).
  После code review добавлена защита: `ModelError`, если `motor_exit_area` больше площади
  диска базы (иначе коэффициент тихо уходил в отрицательную область — нарушение инварианта
  §12.4 "каждый член DragBreakdown неотрицателен").
- `base_step_cd(...)` — член кольцевого перепада диаметров между соседними компонентами
  (D3, опция A). Строго ноль на "чистой" геометрии.
- Обе половины — отдельные функции (не кортеж), чтобы RP-028 мог положить их прямо в
  `DragBreakdown.base` / `DragBreakdown.base_step` без распаковки.

## Public surface

```python
from rocket_physics.models.aerodynamics.openrocket.base import (
    base_cd_component,
    base_cd,
    base_step_cd,
)

def base_cd_component(mach: np.ndarray) -> np.ndarray: ...

def base_cd(
    geometry: VehicleGeometry,
    mach: np.ndarray,
    *,
    motor_exit_area: float,
    reference_area: float,
) -> np.ndarray: ...

def base_step_cd(
    geometry: VehicleGeometry,
    mach: np.ndarray,
    *,
    reference_area: float,
) -> np.ndarray: ...
```

## For RP-023 (`transitions.py`, the very next ticket)

Import `base_cd_component` **sideways** (both L1, same `openrocket` package):

```python
from rocket_physics.models.aerodynamics.openrocket.base import base_cd_component
```

It is a pure function of `mach` only — no `geometry`/`reference_area` coupling, so it drops
straight into a boattail-pressure-drag term the same way `base.py` itself uses it internally.
Signature is stable; do not pass anything else positionally (keyword-only args are not used on
this one — it's a single positional `mach`).

## For RP-028 (`buildup.py`, assembly)

Call `base_cd` and `base_step_cd` **separately** — they are not combined into one return value
on purpose, since `DragBreakdown` (architecture §7.1) keeps `base` and `base_step` as two
distinct `np.ndarray` fields:

```python
breakdown_base = base_cd(
    geometry, mach, motor_exit_area=motor_exit_area, reference_area=geometry.reference_area
)
breakdown_base_step = base_step_cd(geometry, mach, reference_area=geometry.reference_area)
```

**`base_cd` can raise `ModelError`.** Added after the first code-review pass (architecture
§12.4's Class D invariant -- "every `DragBreakdown` term is non-negative across the Mach grid"
-- would otherwise silently fail once a vehicle's motor nozzle is larger than its own base
disk). If `drag_buildup` ever lets a caller supply geometry/motor combinations it hasn't
cross-validated itself, this exception can reach it; `config/motor.py`'s own
`nozzle_exit_area` should normally be small relative to `geometry.base_diameter` for any
physically sane vehicle, so this is expected to be rare in practice, not a case `drag_buildup`
needs to pre-check before calling `base_cd` -- letting it propagate as `ModelError` is the
same "fail loudly on nonphysical input" convention `friction_cd`/`nose_pressure_cd` already use.

`motor_exit_area` is `drag_buildup`'s own responsibility to pick based on its `burning: bool`
parameter (architecture §7.6): `0.0` while coasting, `config/motor.py`'s own
`nozzle_exit_area` while burning. Neither function in `base.py` reads `config/motor.py` or
knows about `burning` — both are pure functions of their own arguments, per the ticket's
explicit instruction.

Both return values are already rescaled to whatever `reference_area` the caller passes in
(normally `geometry.reference_area`, i.e. `S_ref`) — no further area-ratio multiply needed
before assigning into `DragBreakdown`.

## Implementation notes

- `base_step_cd` walks `geometry.body_components` pairwise (upstream, downstream) and compares
  `_aft_diameter(upstream)` against `_fore_diameter(downstream)`. In this project's schema the
  only pair that can legally disagree is `(aft_tube | mid_transition | forward_tube,
  tail_transition)` — every other adjacent pair is forced to match exactly by
  `VehicleGeometry`'s own `model_validator`s (RP-017 §4.3). The loop is written generically
  (not hardcoded to `tail_transition`) to stay faithful to OpenRocket's own
  `calculateBaseDrag` loop (`dev/docs/stoney-c3-research-notes.md` §2), in case a future ticket
  relaxes another continuity rule.
- A forward-facing step (`r_upstream < r_downstream`) raises `ModelError` rather than being
  silently skipped or negated — per the ticket, `VehicleGeometry`'s own validation should
  already have rejected that geometry, so reaching this branch means a bug upstream.
- `_aft_diameter`/`_fore_diameter` in `base.py` are small private re-implementations of the
  same-named private helpers in `config/geometry.py` (not imported — that module's own helpers
  are not part of its public surface, and `base.py` only needs this one small slice of them).
