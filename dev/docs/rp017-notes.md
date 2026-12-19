## Кратко (RU)

Заметки для разработчика RP-018 (и последующих тикетов стадии) по тому, что RP-017 уже
построил в `config/geometry.py` и `config/rocket.py`. Ключевое: `VehicleGeometry` и её
производные свойства (`reference_area`, `reference_diameter`, `total_length`, `wetted_area_body`,
`body_radius_at(x)`) — теперь единственный источник правды; `Rocket.reference_area` и т.п.
остаются декларативными полями, но перекрёстная проверка (`REFERENCE_CONSISTENCY_RTOL = 1e-6`)
не даёт им расходиться с геометрией. Носовой конус считается как закрытая форма конуса для ЛЮБОЙ
формы (`shape`) — полная квадратура для ogive/ellipsoid/power/parabolic/haack — задача RP-018
(`models/aerodynamics/openrocket/shapes.py`, пока не создан). Ниже — технические детали на
английском для следующего разработчика.

---

Notes for whoever implements RP-018 (and later tickets in this stage) that build on
`config/geometry.py` / `config/rocket.py` as landed by RP-017.

### What's already there

- `VehicleGeometry` + `NoseCone`/`BodyTube`/`Transition`/`FinSet`/`LaunchLug` in
  `src/rocket_physics/config/geometry.py`.
- `VehicleGeometry.body_components` returns an ordered tuple of present body components (nose,
  tubes, transitions) -- fins and the launch lug are not body components.
- `VehicleGeometry.body_radius_at(x: float) -> float` is already piecewise over the stack:
  linear taper for the nose, constant for tubes, linear interpolation for transitions. **It
  treats every nose `shape` as a right circular cone** (closed form) -- this is the thing
  RP-018's quadrature work needs to override/extend, not reinvent. If RP-018 adds a
  `models/aerodynamics/openrocket/shapes.py` with per-shape radius/area functions, the natural
  seam is to make `body_radius_at`/`wetted_area_body` dispatch to that module for the nose's
  `shape` field instead of always using the cone formula -- `_cone_lateral_area` in
  `geometry.py` is the one spot to replace/extend.
- `VehicleGeometry.max_diameter_component -> str` names which field (e.g.
  `"forward_tube.diameter"`) sets `max_body_diameter` -- used by `Rocket`'s cross-check error
  messages. Reuse it if you need the same "which component is responsible" wording elsewhere.
- `GEOMETRY_CONTINUITY_RTOL` (1e-9, relative) gates nose/tube/transition diameter-matching
  checks; `REFERENCE_CONSISTENCY_RTOL` (1e-6, relative) gates `Rocket`'s own cross-check.
  `_STATION_BOUNDARY_ATOL` (1e-9, absolute) gates `body_radius_at`'s span-boundary matching and
  the fin-station validator. All three live in `geometry.py`, not `tests/tolerances.py` (that
  file is test-only).
- `SHAPE_PARAMETER_MIN`/`MAX` (0.0/1.0) are the deliberately generic placeholder range for
  `shape_parameter` on both `NoseCone` and `Transition` -- RP-018/RP-022 should replace these
  with a per-shape table (OpenRocket's own kappa/n/k/C ranges differ per shape), not just widen
  this one range.

### Things that are NOT done yet (by design, this ticket's scope)

- No `models/aerodynamics/openrocket/` package exists yet -- that's RP-018.
- `wetted_area_body`'s nose term and `body_radius_at`'s nose branch are cone-only, regardless of
  the declared `shape`. Known to be an approximation for ogive/ellipsoid/power/parabolic/haack.
- Per-shape `shape_parameter` range validation is NOT implemented (generic `[0, 1]` only).
- `Transition.shape`/`shape_parameter` are stored but not consulted by anything yet (only
  relevant when a transition is a shoulder, per the field's own docstring).

### Fixture note

`tests/data/demo_rocket.toml`'s `[rocket.geometry]` tables are deliberately minimal (nose +
forward_tube + fins only, no mid_transition/aft_tube/tail_transition/launch_lug) -- that fixture
is reused across many existing test files (`test_scenario.py`, `test_flight.py`, `test_api.py`),
and its `reference_area=0.02`/`length=1.2` are pinned by other tests' golden expectations. Don't
"enrich" it with more components for a later ticket without checking every consumer first.
