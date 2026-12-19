# Tickets — OpenRocket component-buildup aerodynamics + centre-of-mass travel and static margin

**Status: FINAL — all four decisions resolved by the user (2026-12-09); pending the architecture
approval gate, then wave 1.** Per `architecture-openrocket-aero.md` §14: **D1 = option C** — keep
`reference_area`/`reference_diameter`/`length` as mandatory user-settable fields and add a validator
cross-checking them against the geometry (**not** the recommended removal-to-properties);
**D2 = option B** — the wiring wave (RP-033) is in scope now; **D3 = option A** — allow the
mid-tube diameter step and charge a separate `base_step` term; **D4 = option C** — add an explicit
`Motor.propellant_station` field. Start at **RP-017**.

## Кратко (RU)

- Разбивка на 17 тикетов (RP-017 … RP-033) по спеке `architecture-openrocket-aero.md`.
- **D1 решён вариантом C:** поля `reference_area`/`reference_diameter`/`length` остаются
  обязательными, добавляется валидатор сверки с геометрией (`REFERENCE_CONSISTENCY_RTOL = 1e-6`,
  ошибка при расхождении). Схема TOML не ломается, но **существующие фикстуры внутренне
  противоречивы** и их придётся починить: в `demo_rocket.toml` `reference_area = 0.02` против
  `reference_diameter = 0.05` (расхождение 10.2×). Решение — сдвинуть **диаметр** на `0.15957691`,
  оставив площадь `0.02`: площадь — единственное из трёх полей, которое читает код, поэтому ни одно
  существующее ожидаемое число не меняется. Входит в RP-017, отдельного тикета нет.
- Порядок: **волна 1** — схема геометрии (RP-017) и профили форм (RP-018), плюс независимые
  RP-029 (`x_m(t)`) и RP-019 (вязкость по Сазерленду). **Волна 2** — восемь параллельных тикетов
  по одному слагаемому сопротивления каждый + нормальная сила. **Волна 3** — сборка (3.97),
  подача в адаптеры, метрика запаса устойчивости. **Волна 4** — фикстуры трёх (точнее шести)
  MATLAB-ракет. **Волна 5** — LaTeX (последним: метки должны совпадать с кодом). **Волна 6** —
  проводка в сценарий (RP-033, включена по решению D2).
- Каждый тикет тестируется **против своих собственных входов/выходов** (класс A — аналитические
  закрытые формы), так что он проверяем в одиночку, не дожидаясь остальных.
- Фикстуры: **шесть** геометрий, не три — DRAG- и LIFT-скрипты описывают *разные* ракеты.
  Ожидаемые значения лежат в JSON с полем `oracle`; тест их не хардкодит, поэтому замена
  «наша транскрипция» → «настоящий вывод OpenRocket (.ork)» (Q8) — это правка данных, не кода.
- Таблицы Stoney **уже полностью выписаны** в `stoney-c3-research-notes.md` (все девять, все
  числа) — добирать из GitHub ничего не нужно (Q1). Остаточная проверка байт-в-байт против
  текущего HEAD — опциональная, не блокирующая.
- Блок Маха 0.1–0.7 и блок по углу атаки из MATLAB **не переносятся** (Q5, §2 спеки).

---

## Ground rules carried over (unchanged)

Full text: `task-stage1.md` § "Ground rules for every ticket" and `task-stage2.md`'s two additions.
In force here without exception: **TDD first** (tests before code, `mattpocock-skills:tdd`), no
shell out of `src/`, purity (Seam 4), SI units inside the core, `src/` must not know "fx27", **no
inline tolerances** (import from `tests/tolerances.py`), and **named spec slice only** — `Grep -n`
the anchor in `architecture-openrocket-aero.md`, then `Read` with `offset`/`limit`. Never a bare
`Read` of the whole spec.

Three additions specific to this stage:

1. **Do not open `temporary/techdoc.pdf`, the MATLAB `.m` files, or OpenRocket's Java source.**
   Everything needed is already extracted into `openrocket-aero-proposal.md` (§2–§6) and
   `stoney-c3-research-notes.md`. The spec's §16 maps need → document. Re-reading the PDF is wasted
   context, and re-deriving an equation that §2 already states verbatim is a defect, not diligence.
2. **Every module states which reference area its return value carries.** Per-component
   coefficients (the thesis's `•` subscript) must never leave their owning module; the rescale to
   `S_ref` is explicit and separately tested. The spec calls this "the single most common place to
   introduce a silent factor error".
3. **Every equation implemented needs its `Implements: eq:...` docstring line**, and the matching
   `\label{}` must already exist in `dev/docs/latex/` — which is why the LaTeX ticket (RP-031) is
   sequenced to land **with or before** the code citing a new label. `uv run pytest
   tests/test_model_docs.py` is blocking and has no marker.

| Thing | Value |
|---|---|
| Repo root | `D:/Projects - Ongoing/rocket-physics-2` (work in the assigned worktree) |
| Spec for this stage | `dev/docs/architecture-openrocket-aero.md` — cite by section (§1–§16), never read whole |
| Method extraction (equations) | `dev/docs/openrocket-aero-proposal.md` §2, §3, §4; defects list §6 |
| Stoney tables + OR source quotes | `dev/docs/stoney-c3-research-notes.md` §1, §2 |
| Green = | `uv run ruff check .`, `uv run ruff format --check .`, `uv run pytest` (default markers), `uv run pytest tests/test_model_docs.py`, `tests/test_layering.py` |

---

## Execution order

| Wave | Tickets | Notes |
|---|---|---|
| 1 | **RP-017**, then **RP-018**; **RP-029** and **RP-019** in parallel with both | RP-017 alone first: it retypes `Rocket.geometry` and every later ticket's diff assumes it. RP-018 needs RP-017's shape enum. RP-029 (`x_m(t)`) and RP-019 (viscosity) touch disjoint trees and can run alongside. |
| 2 | **RP-020, RP-021, RP-022, RP-023, RP-024, RP-025, RP-026, RP-027** | Eight parallel tickets, one file each, disjoint. RP-023 (transitions) depends on RP-022 (nose wave) *as an import*, so run RP-022 first inside that pair or accept the dependency. |
| 3 | **RP-028**, then **RP-030** | RP-028 assembles (3.97) and the adapter feeds; RP-030 is the static-margin metric (needs RP-029 only). |
| 4 | **RP-031** | Fixtures for the six cross-check vehicles. Needs RP-028. |
| 5 | **RP-032** | LaTeX. Alone, last — but its labels must be in place for any ticket citing them; see note under RP-032. |
| 6 | **RP-033** *(in scope — D2 resolved as option B)* | Scenario-level wiring + end-to-end test. |

**Scope ends at RP-033**, inclusive. Nothing from M2/M3 physics, nothing with an `α` in it,
nothing from `architecture-stage1.md`'s deferred RP-009…RP-012.

Done when: all four `green =` commands above pass; every ticket's own listed existing test passes
under its updated content; `architecture-openrocket-aero.md` §2's out-of-scope list has not been
violated by any diff. Then stop and report — the user decides what comes next.

---

## Wave 1 — foundation

### [RP-017] Vehicle geometry schema; `Rocket.geometry` retyped; reference cross-check validator
- **Module/boundaries:** `src/rocket_physics/config/geometry.py` (new), `src/rocket_physics/config/rocket.py`, `tests/unit/config/test_geometry.py` (new), `tests/unit/config/test_rocket.py`, `tests/data/demo_rocket.toml`, plus the inline `Rocket(...)` constructions in `tests/unit/config/test_scenario.py`, `tests/unit/config/test_dispersion.py`, `tests/unit/types/test_simulation_result.py`, `tests/unit/simulations/test_flight.py`
- **Assignee:** developer
- **depends_on:** []
- **parallel_safe:** false *(every later ticket imports this schema)*
- **Spec slice:** `architecture-openrocket-aero.md` §4 in full (§4.1 component models, §4.2 derived properties + the "these properties are the authority" paragraph, §4.3 validation rules, §4.4 the validator + blast radius + the fixture-correction table), §14 D1 and D3 for the resolved options, §12.2 for the `demo_rocket.toml` target
- **Size:** L (the largest ticket in the stage)

Build `VehicleGeometry` + the five component models exactly as §4.1 types them. Implement every
derived property in §4.2's table (`body_radius_at`, `wetted_area_*`, `fin_root_radius`,
`max_body_diameter`, …) — the nose's wetted area and volume come from RP-018, so implement the
cone/frustum closed forms here and let RP-018 generalise them (keeps this ticket's tests
self-contained).

**D1's cross-check validator is part of this ticket — no separate ticket.** Per §4.4:

- `Rocket.reference_area`, `reference_diameter` and `length` **stay** mandatory, user-settable
  fields. **Do not turn them into properties and do not delete them** — that was the rejected
  recommendation. `geometry` is the only field whose type changes.
- Add one `model_validator(mode="after")` on `Rocket` comparing each of the three against
  `geometry.reference_diameter` / `geometry.reference_area` / `geometry.total_length` within
  `REFERENCE_CONSISTENCY_RTOL = 1e-6` (a new module constant in `config/geometry.py` — **not** in
  `tests/tolerances.py`, that file is for test tolerances). Raise `ValidationError` naming the
  field, the declared value, the geometry-derived value, and which component sets the maximum
  diameter. Tests: one accepting case, plus one rejecting case **per field**.
- Every model still reads `geometry.reference_area`, never `Rocket.reference_area` (§4.2) — the
  validator is what guarantees they agree.
- `simulations/flight.py` must come out of this ticket **untouched**; if your diff touches it,
  something is wrong.

**The fixtures are currently self-inconsistent and the validator rejects them** — expected, and
specified in §4.4, not a problem to solve creatively:

| Fixture | Declared | True `π/4 d²` | Fix |
|---|---|---|---|
| `tests/data/demo_rocket.toml` | `area 0.02`, `diameter 0.05` | `1.9635e-3` (10.2×) | set `reference_diameter = 0.15957691` (`= sqrt(4·0.02/π)`) and give the geometry that maximum diameter; **keep `reference_area = 0.02` and `length = 1.2`** |
| `tests/unit/config/test_rocket.py` inline dict | `area 0.02`, `diameter 0.15` | `1.7671e-2` (13%) | same treatment |

Why the diameter gives and not the area: `reference_area` is the **only** one of the three that any
code path reads (`flight.py:277`), so leaving it at `0.02` keeps every existing drag force,
trajectory and golden expectation numerically identical. **If any expected number in
`tests/unit/simulations/test_flight.py` or `tests/unit/test_api.py` moves, stop and report** — that
means `reference_area` changed and the fixture edit was done the other way round.

### [RP-018] Nose/transition shape profiles: `r(x)`, wetted area, enclosed volume
- **Module/boundaries:** `src/rocket_physics/models/aerodynamics/openrocket/__init__.py` (new, minimal), `.../openrocket/shapes.py` (new), `tests/unit/models/aerodynamics/test_openrocket_shapes.py` (new)
- **Assignee:** developer
- **depends_on:** [RP-017]
- **parallel_safe:** true *(own files; only reads RP-017's `NoseShape` literal)*
- **Spec slice:** §5.2 (`shapes.py` row), §4.2 (which properties consume it), §13 (quadrature rule), §12.1 (the closed forms to test against)
- **Size:** M

Six shapes: `conical`, `ogive`, `ellipsoid`, `power`, `parabolic`, `haack`. Each needs `r(x)` on
`[0, l]` with `r(l) = base_radius`. Then `wetted_area`, `enclosed_volume`, `planform_area` by
`scipy.integrate.quad`, with the closed forms used where they exist (cone, cylinder, frustum) and
the quadrature path **tested against those closed forms** — that is the whole correctness argument.
The Haack profile with `C = 0` is the Von Kármán shape all three MATLAB vehicles use; its formula
is in `openrocket-aero-proposal.md` §6.4.

### [RP-019] Sutherland viscosity
- **Module/boundaries:** `src/rocket_physics/models/atmosphere/viscosity.py` (new), `src/rocket_physics/constants.py`, `tests/unit/models/test_atmosphere_viscosity.py` (new), `tests/unit/test_constants.py`
- **Assignee:** developer
- **depends_on:** []
- **parallel_safe:** true
- **Spec slice:** §6.1 in full (including the "already checked" paragraph — do **not** re-derive the MATLAB equivalence)
- **Size:** S

Pure function of temperature, the paper's own form and constants. `Implements:
eq:atmosphere:viscosity` — that label does not exist yet (RP-032 adds it), so either land RP-032's
`atmosphere.tex` edit with this ticket or omit the `Implements:` line and add it in RP-032. State
which you did in the report.

### [RP-029] Centre-of-mass travel `x_m(t)`
- **Module/boundaries:** `src/rocket_physics/models/mass/centre_of_mass.py` (new), `tests/unit/models/test_mass_centre_of_mass.py` (new), `src/rocket_physics/config/motor.py`, `tests/unit/config/test_motor.py`, `tests/data/demo_rocket.toml`
- **Assignee:** developer
- **depends_on:** [RP-017] *(for `demo_rocket.toml` only — no code dependency)*
- **parallel_safe:** false *(shares `tests/data/demo_rocket.toml` with RP-017; otherwise fully disjoint from the aerodynamics tree, so it can run immediately after RP-017 alongside wave 2)*
- **Spec slice:** §9.1, §9.2 in full, §14 D4 (resolved: option C)
- **Size:** S/M

**D4 is resolved as option C:** add a new explicit `Motor.propellant_station: float` field (axial
station aft of the nose tip, the same axis as every other station in the project), used as `x_p`.
**Leave `Motor.cg_offset` alone** — its meaning is still undocumented and is not this ticket's to
define; do not reinterpret it, do not remove it. Add `propellant_station = 0.7` to
`demo_rocket.toml`'s `[motor]` block and to `test_motor.py`'s fixture dict.

`CentreOfMass.station(t)` and `.propellant_mass(t)`. `x_p` constant in this stage (§9.2's first
bullet — do not invent a burn-front model). Two mandatory tests beyond the closed forms: the
two-point lever arm at `t = 0` and at `t >= burn_time`, and the agreement test
`-d/dt propellant_mass(t) == LinearBurnMass.flow_rate(t)` on a grid (§12.4).

---

## Wave 2 — one drag term per ticket

All eight share: **spec slice §7 (only their own subsection) + §5.2's row for their module + §7.1
for `DragBreakdown`'s field they fill + §12.1's branch-boundary rule.** All eight are
`parallel_safe: true` with `depends_on: [RP-017, RP-018]` unless stated otherwise, and each owns
exactly one new source file plus one new test file.

### [RP-020] Flow reference and Reynolds number
- **Module/boundaries:** `.../openrocket/flow.py` (new), `tests/unit/models/aerodynamics/test_openrocket_flow.py` (new)
- **depends_on:** [RP-017, RP-019]
- **Spec slice:** §6.2 in full
- **Size:** S

Both constructors (`from_atmosphere`, `explicit`), `reynolds(mach)`, `beta(mach)`. `ModelError` when
the atmosphere returns `None` for temperature or speed of sound — **test that explicitly with
`ConstantAtmosphere`**; a `NaN` here is the failure mode §6.2 exists to prevent.

### [RP-021] Skin friction
- **Module/boundaries:** `.../openrocket/friction.py` (new) + its test
- **depends_on:** [RP-017, RP-020]
- **Spec slice:** §7.2 in full; equations (3.78)–(3.85) from `openrocket-aero-proposal.md` §2.1
- **Size:** M

Three regimes, two compressibility corrections, **the switch at `Ma = 1` with no blend** (§7.2
decision 1 — the MATLAB blends; do not), the `max(rough, turb)` floor rule, and (3.85)'s conversion.
Output is already at `S_ref`; assert that in a test.

### [RP-022] Stagnation curve, Stoney `C_3` tables, nose pressure drag
- **Module/boundaries:** `.../openrocket/stagnation.py` (new), `.../openrocket/stoney_data.py` (new), `.../openrocket/nose_wave.py` (new) + their tests
- **depends_on:** [RP-017, RP-018]
- **Spec slice:** §7.3 in full (route table, (B.9), the sub-table-range power-law fit, the extrapolation rules, the provenance note); data source `stoney-c3-research-notes.md` §1
- **Size:** L

**Q1 status — no fetch required.** All nine tables, every numeric point, the shape→table switch,
`calculateStagnationCD` and the (B.9) loop are already quoted in `stoney-c3-research-notes.md` §1.
Transcribe them as module-level `tuple` constants with the NASA TR-R-100 citation comment in the
docstring. Two things to record in the docstring rather than act on:

- the tables came from a **javatips.net mirror** of an older `net.sf.openrocket` checkout,
  corroborated against current HEAD by GitHub issue #3530 but not byte-verified. **Optional, not
  blocking:** re-fetch `core/src/main/java/info/openrocket/core/aerodynamics/barrowman/SymmetricComponentCalc.java`
  via Firecrawl / `raw.githubusercontent.com` and diff the nine arrays. If you do, say so and
  report any diff; if you do not, the fixtures are unaffected — all three cross-check vehicles use
  `haack`/`C = 0`, i.e. the `vonKarman` table alone;
- the parameter blending for `power`/`parabolic`/`haack` is the research agent's **reading** of
  `calculateNoseInterpolator`, not a verbatim quote. Implement piecewise-linear in the parameter and
  test the endpoint behaviour (parameter exactly at a breakpoint reproduces that table).

Also: the `C_3(Ma_first) = 0` divide-by-zero case (every table but `ellipsoid`/`x14`), flat
extrapolation above the last point, and `0.82` **only** for `shape == "ogive"` (§7.3; the MATLAB
misapplies it — `openrocket-aero-proposal.md` §6.4).

### [RP-023] Transitions: shoulder and boattail
- **Module/boundaries:** `.../openrocket/transitions.py` (new) + its test
- **depends_on:** [RP-017, RP-022]
- **parallel_safe:** false *(imports RP-022's nose machinery; run after it)*
- **Spec slice:** §7.4 in full
- **Size:** M

Shoulder → the full §7.3 route on the transition's own shape and fineness, referenced to
`π/4 (d_b² − d_f²)`, **no 0.82 unless ogive**, and the `Ma = 1…1.3` interpolation on the supersonic
branch too. Boattail → (3.88) with `A_base` the **annulus** (Q4), implemented in the collapsed form
§7.4 gives, with the comment that explains why `A_boattail` is absent. The
`supersonic_shoulder_extrapolation` flag per §7.4 — a returned value, not a `warnings.warn`.
Boundary tests at `γ = 0.5`, `1`, `2`, `3`, `3.5`.

### [RP-024] Fin pressure drag
- **Module/boundaries:** `.../openrocket/fins_drag.py` (new) + its test
- **Spec slice:** §7.5 in full
- **Size:** M

All three profiles, the three-branch rounded leading edge, `cos²Γ_L`, and the `N t s` reference
area. Include the comment explaining why fin *thickness* drag is absent (it is in (3.85)).

### [RP-025] Base drag and inter-component annulus steps
- **Module/boundaries:** `.../openrocket/base.py` (new) + its test
- **Spec slice:** §7.6 in full; `stoney-c3-research-notes.md` §2 for `calculateBaseDrag`'s logic
- **Size:** M
- **Note:** **D3 is resolved as option A**, so the `base_step` half is **in scope** — implement both
  the terminal full-disk base drag and the inter-component annulus steps, exactly as §7.6 splits
  them. `base_step` must be `0` on any geometry that passes §4.3's continuity rule; test that.

### [RP-026] Parasitic drag (launch lugs / rail buttons)
- **Module/boundaries:** `.../openrocket/parasitic.py` (new) + its test
- **Spec slice:** §7.7 in full
- **Size:** S

Implement the **thesis**, including the `max{1.3 − 0.3 l/d, 1}` multiplier the MATLAB drops, and
(3.96)'s reference area. §12.3 item 4 explains the resulting (expected, documented) 1.8% delta
against the MATLAB on this term — do not "fix" it toward the MATLAB.

### [RP-027] Normal force, centre of pressure, and the `β` extension
- **Module/boundaries:** `.../openrocket/normal_force.py` (new) + its test
- **depends_on:** [RP-017, RP-018]
- **Spec slice:** §8 in full
- **Size:** L

Everything in §8's "in scope" table and **nothing** in its out-of-scope list. The two traps, both
spelled out in §8: the nose slope is `2(d_nose/d_ref)²`, not `2`; and there is **no sign flip on
the way in** — the thesis is already in the project's rocketry convention.

---

## Wave 3 — assembly, adapter feeds, metric

### [RP-028] `(3.97)` assembly, `DragBreakdown`, and the adapter feeds
- **Module/boundaries:** `.../openrocket/buildup.py` (new), `.../openrocket/tables.py` (new), `.../openrocket/__init__.py` (public surface), `src/rocket_physics/models/README.md`, plus their tests
- **Assignee:** developer
- **depends_on:** [RP-020, RP-021, RP-022, RP-023, RP-024, RP-025, RP-026, RP-027]
- **parallel_safe:** false
- **Spec slice:** §7.1, §7.8, §5.3, §10 in full, §12.4 (self-consistency tests)
- **Size:** M

`drag_buildup(...) -> DragBreakdown` with the `burning` switch; the three builders of §10; the
`__all__` of §5.3; one paragraph in `models/README.md` saying the subpackage is a **pure
un-registered source**, not an `AeroModel` (the §22 D3 precedent). Class-D tests from §12.4:
total-equals-sum, non-negativity, `base_step == 0` on a clean geometry, the `S_ref`-scaling
property test, and the `barrowman_coefficients` equivalence at `Ma → 0`. Add
`CROSSCHECK_OPENROCKET` (`rtol = 1e-6`) to `tests/tolerances.py`.

### [RP-030] Static-margin metric
- **Module/boundaries:** `src/rocket_physics/metrics/stability.py` (new), `src/rocket_physics/metrics/__init__.py`, `tests/unit/metrics/test_stability.py` (new)
- **Assignee:** developer
- **depends_on:** [RP-029]
- **parallel_safe:** true *(disjoint from the aerodynamics tree; `x_cp` enters as a number)*
- **Spec slice:** §9.3 in full
- **Size:** S

`static_margin` and `static_margin_history`. `metrics/` must **not** import the aerodynamics
subpackage (§9.3) — the caller composes. Include §12.4's caliber-invariance property test.

---

## Wave 4 — cross-check fixtures

### [RP-031] The six MATLAB cross-check vehicles
- **Module/boundaries:** `tests/data/openrocket_aero/vehicles.toml` (new), `tests/data/openrocket_aero/expected/{v1d,v2d,v3d,v1l,v2l,v3l}.json` (new), `tests/unit/models/aerodynamics/test_openrocket_crosscheck.py` (new), `tests/conftest.py` (loader fixture only)
- **Assignee:** developer
- **depends_on:** [RP-028, RP-027]
- **parallel_safe:** false
- **Spec slice:** §12.3 in full (the six-geometry table + all five "facts to write into the fixture files"), §12.5 in full (file layout, the JSON shape, the three swap rules)
- **Size:** M

The six geometries exactly as §12.3 tabulates them — **six, not three**: the DRAG and LIFT scripts
describe different rockets and merging them would be wrong.

Three things this ticket must get right, all from §12.5:

1. **No number is hardcoded in the test.** `d_ref`, the flow reference and the Mach grid come from
   the oracle JSON; build `FlowReference.explicit(**file["flow"])` so the *oracle's* atmosphere is
   used. This is the mechanism that makes Q8's `.ork` swap a data-only change.
2. **Empty arrays mean "oracle not supplied yet"** → `pytest.skip` with a message naming the file
   and its `oracle` field. Structure, loader and comparison land now; the numbers land when the
   user produces them (MATLAB now, `.ork` later). **Do not invent expected values, and do not
   generate them from our own implementation** — a golden produced by the code under test proves
   nothing and would have to be deleted when the real oracle arrives.
3. **`known_deltas` is data**, carrying the per-term documented deviations (the parasitic reference
   area, and `base_step` on `v2d` under D3 option A). `"oracle": "openrocket-ork"` plus an empty
   `known_deltas` must require **zero** code edits.

Also record, in `vehicles.toml`'s comments: `v3d`'s `(0.08/0.103)² = 0.60307` rescale (§12.3 item 1),
`v2d`'s both-transitions-are-zero fact (item 2), `v2d`'s diameter step (item 3), and that the LIFT
fixtures have no stations so `x_cp` has no oracle (item 5). The two filename-vs-content swaps in
`DRAG/` are noted in the table — **do not port by filename.**

---

## Wave 5 — LaTeX

### [RP-032] `aerodynamics.tex`, `mass.tex`, `atmosphere.tex` and the backlog
- **Module/boundaries:** `dev/docs/latex/models/aerodynamics.tex`, `dev/docs/latex/models/mass.tex`, `dev/docs/latex/models/atmosphere.tex`, the aerodynamics backlog section under `dev/docs/latex/backlog/`, plus the `Implements:` docstring lines in every module from waves 1–4
- **Assignee:** developer
- **depends_on:** [RP-028, RP-029, RP-030, RP-019]
- **parallel_safe:** false
- **Spec slice:** §11 in full (§11.1 the new paragraph + the label table + the four stale `\notsim` rows + nomenclature, §11.2 mass, §11.3 atmosphere, §11.4 backlog, §11.5 the checker mechanics)
- **Size:** L

**Sequencing caveat, read §11.5 before starting:** assertion 1 of `check_model_docs.py` means a
module citing `Implements: eq:aero:skin-friction` fails the suite until that label exists. Two legal
orders — (a) land this ticket's `.tex` edits *first* and let waves 1–4 add their `Implements:` lines
as they go, or (b) have waves 1–4 omit the lines and add all of them here. **(a) is preferred**, in
which case this ticket splits: the `.tex` labels early, the `\notsim` corrections and nomenclature
at the end. Say which order you used.

Specific items that are easy to miss: the `x_{\text{cp}}` nomenclature entry becomes **wrong**
(`β` makes `x_cp` Mach-dependent) and must be reworded; `\mathit{Re}` is **already declared in
`atmosphere.tex`** — do not redeclare it; check `γ` for a collision with the specific heat ratio
before using it for the boattail ratio; and marker spans are positional, so a `\notsim` only exempts
a label that precedes it.

---

## Wave 6 — scenario wiring (in scope: D2 resolved as option B)

### [RP-033] Scenario-level wiring: list-valued params, ISA registration, end-to-end test
- **Module/boundaries:** `src/rocket_physics/config/selection.py`, `src/rocket_physics/models/registry.py`, `tests/unit/models/test_registry.py`, `tests/unit/config/test_selection.py`, `tests/unit/simulations/test_flight.py` (one new end-to-end case), `tests/data/` (one new scenario TOML)
- **Assignee:** developer
- **depends_on:** [RP-028]
- **parallel_safe:** false
- **Spec slice:** §10.4, §14 D2 (resolved: option B), §16's registry/`params` bullets
- **Size:** S/M
- **In scope** — D2 was resolved as option B. This is the only ticket in the stage permitted to
  touch `config/selection.py` and `models/registry.py`; §10.4's "untouched" rule still binds every
  other ticket.

Widen `ModelSelection.params` to `float | int | str | bool | list[float]` (still JSON/TOML-safe, so
§5.1's rule holds); register `IsaTroposphere` as `atmosphere.isa`; **rename and update**
`test_register_builtin_adapters_populates_exactly_the_seven_builtin_ones` (the count is in the
function name). Then one end-to-end test: a scenario using `atmosphere.isa` +
`aerodynamics.tabulated` with a table built by `build_tabulated_aero_config`, asserting the
trajectory differs from the constant-`C_X0` baseline in the direction a transonic drag rise
predicts. `simulations/flight.py` stays untouched even here.

---

## Ticket summary

| ID | One line | Size | Wave | Blocked on |
|---|---|---|---|---|
| RP-017 | `VehicleGeometry` schema; `Rocket.geometry` retyped; **reference cross-check validator** (D1 opt. C) + fixture correction | L | 1 | — |
| RP-018 | Nose/transition shape profiles: `r(x)`, wetted area, volume | M | 1 | RP-017 |
| RP-019 | Sutherland viscosity + constants | S | 1 | — |
| RP-029 | `x_m(t)` centre-of-mass travel + new `Motor.propellant_station` (D4 opt. C) | S/M | 1 | RP-017 |
| RP-020 | `FlowReference`: fixed-altitude ρ/a/μ, `Re(Ma)`, `β(Ma)` | S | 2 | RP-019 |
| RP-021 | Skin friction (3.78)–(3.85), switch at Ma=1, no blend | M | 2 | RP-020 |
| RP-022 | Stagnation (B.1)/(B.2) + nine Stoney tables + nose wave drag | L | 2 | RP-018 |
| RP-023 | Transitions: shoulder-as-nose + boattail (3.88), annulus `A_base` | M | 2 | RP-022 |
| RP-024 | Fin pressure drag (3.89)–(3.93) | M | 2 | RP-017 |
| RP-025 | Base drag (3.94) + inter-component annulus `base_step` (D3 opt. A) | M | 2 | RP-017 |
| RP-026 | Parasitic drag (3.95)/(3.96), thesis form not MATLAB's | S | 2 | RP-017 |
| RP-027 | Normal force, exact per-component CP, fin `C_Nα` with `β` | L | 2 | RP-018 |
| RP-028 | (3.97) assembly, `DragBreakdown`, the three adapter feeds | M | 3 | wave 2 |
| RP-030 | `static_margin` / `static_margin_history` metric | S | 3 | RP-029 |
| RP-031 | Six MATLAB cross-check fixtures + `.ork`-ready oracle files | M | 4 | RP-028 |
| RP-032 | LaTeX: new build-up paragraph, labels, stale `\notsim`, nomenclature | L | 5 | all |
| RP-033 | list-valued `params` + `atmosphere.isa` registration + e2e test (D2 opt. B) | S/M | 6 | RP-028 |

**17 tickets, unchanged in count and order from the pre-decision plan.** D1's resolution changed
RP-017's *content* (a validator plus a fixture correction, instead of removing three fields) but not
the ticket set; D2/D3/D4 confirmed what was already written. No ticket was added, split or dropped.
