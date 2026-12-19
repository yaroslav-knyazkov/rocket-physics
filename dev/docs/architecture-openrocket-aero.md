# Architecture — OpenRocket component-buildup aerodynamics (option C) + centre-of-mass travel and static margin

## Кратко (RU)

- Спека на реализацию метода OpenRocket (диссертация Нисканена) как **чистого источника
  коэффициентов** (`models/aerodynamics/openrocket/`), который кормит уже существующие адаптеры
  `TabulatedAero` (кривая `C_X0(Ma)`) и `LinearizedAero` (`c_x0`, `c_z_alpha` в опорном Махе).
  `protocols.py`, `registry.py`, `flight.py` — не трогаются (вариант C из `openrocket-aero-proposal.md` §9).
- `Rocket.geometry: dict[str, float]` заменяется **узкой фиксированной схемой** `VehicleGeometry`
  (нос / передняя труба / опциональный переход / опциональная задняя труба / опциональный хвостовой
  переход / набор перьев / опциональный пусковой упор). Это *не* произвольное дерево компонентов
  OpenRocket — ровно то, что есть в трёх MATLAB-ракетах и `demo_rocket.toml` (Q7).
- `d_ref`/`S_ref` **вычисляются** из геометрии (максимальный диаметр корпуса, по определению
  калибра в диссертации) — это источник правды для всего расчёта (Q6). Поля `Rocket.reference_area`/
  `reference_diameter`/`length` при этом **остаются обязательными полями конфига** (решение D1,
  вариант C): валидатор сверяет их с геометрией и падает при расхождении. Схема TOML не ломается,
  но **существующий `demo_rocket.toml` внутренне противоречив** (`reference_area = 0.02` против
  `reference_diameter = 0.05`, расхождение в 10.2 раза) и его придётся привести в согласие — §4.4.
- Запас устойчивости входит в объём: вместе с ним проектируется и кодируется незакодированная
  модель `x_m(t)` из `mass.tex` (§model:mass:cm) — чистый помощник `models/mass/centre_of_mass.py`
  плюс диагностическая метрика `metrics/stability.py` (Q2).
- Число Рейнольдса — **фиксированное** (одна опорная высота), вязкость по Сазерленду как чистая
  функция от температуры; живой Re (вариант B) записан как отложенный техдолг (Q3).
- Блок Маха 0.1–0.7 (Хёрнер/Мандел) из MATLAB **не переносится вообще** (Q5). Таблицы Stoney взяты
  из исходников OpenRocket — все девять числовых таблиц уже выписаны в
  `stoney-c3-research-notes.md`, добирать ничего не нужно (Q1). `A_base` для boattail — кольцо
  `pi/4 (d_1^2 - d_2^2)`, подтверждено кодом `calculateBaseDrag` (Q4).
- Четыре развилки для пользователя — §14. Утверждение архитектуры — гейт перед реализацией.

## Table of contents

- [1. What this stage is, and what was read to write it](#1-what-this-stage-is-and-what-was-read-to-write-it)
- [2. Explicitly out of scope](#2-explicitly-out-of-scope)
- [3. The fixed premises (Q1–Q8, resolved by the user)](#3-the-fixed-premises-q1q8-resolved-by-the-user)
- [4. Vehicle geometry schema](#4-vehicle-geometry-schema)
- [5. Module layout](#5-module-layout)
- [6. Flow reference and Reynolds number](#6-flow-reference-and-reynolds-number)
- [7. The drag build-up, term by term](#7-the-drag-build-up-term-by-term)
- [8. Normal force, centre of pressure, and the beta extension](#8-normal-force-centre-of-pressure-and-the-beta-extension)
- [9. Centre-of-mass travel and static margin](#9-centre-of-mass-travel-and-static-margin)
- [10. Feeding the existing adapters](#10-feeding-the-existing-adapters)
- [11. LaTeX changes required](#11-latex-changes-required)
- [12. Test and fixture plan](#12-test-and-fixture-plan)
- [13. Non-functional decisions](#13-non-functional-decisions)
- [14. Decision points for the user](#14-decision-points-for-the-user)
- [15. Rejected options](#15-rejected-options)
- [16. Cached source facts](#16-cached-source-facts)

---

## 1. What this stage is, and what was read to write it

This stage implements the drag half of Niskanen's component build-up (the method OpenRocket itself
uses) as a **pure coefficient source**, plus the lift half's *numbers* (`C_{Z_\alpha}`, `x_cp`) as
diagnostics, plus the centre-of-mass travel `x_m(t)` that static margin needs. It is **integration
option C** of `openrocket-aero-proposal.md` §9, which the user accepted: a new subpackage feeding
the adapters that already exist, with no seam change.

Primary inputs, read in full and **not re-derived here**:

| Document | What this spec takes from it |
|---|---|
| `dev/docs/openrocket-aero-proposal.md` | the whole method extraction (§2–§4), MATLAB↔techdoc mapping (§5), MATLAB defects (§6), current-code reality (§7), scope line (§8.3), option C (§9), cached page/equation index (appendix) |
| `dev/docs/stoney-c3-research-notes.md` | the nine Stoney `C_3` tables verbatim from `SymmetricComponentCalc.java`, the shape→table mapping, `calculateStagnationCD`, and `calculateBaseDrag`'s annulus reading |
| `dev/docs/architecture-stage1.md` / `-stage2.md` | layering (L0 config / L1 models), Seam 3 protocols, Seam 4 purity, the §22 D3 precedent (an analytic coefficient source is a pure un-registered helper, not an `AeroModel`) |

Code read directly in this worktree (so no claim below rests on a stale doc marker):
`config/{rocket,motor,selection,_base}.py`, `models/protocols.py`, `models/registry.py`,
`models/aerodynamics/{barrowman,linearized,tabulated}.py`, `models/atmosphere/isa.py`,
`models/mass/linear_burn.py`, `simulations/flight.py` (`_aero_drag_from_models`,
`run_flight_from_scenario`), `metrics/flight.py`, `tools/check_model_docs.py`, `tests/tolerances.py`,
`tests/data/demo_rocket.toml`, and the geometry/OpenRocket blocks of all six MATLAB files.

Five facts from that reading shape the design and are load-bearing below:

1. **`Rocket.reference_area` is read in exactly one place** — `simulations/flight.py:277`,
   `scenario.rocket.reference_area`. Under D1's resolution (the field survives) `flight.py` is
   untouched trivially. `reference_diameter`, `length` and `cg_dry` have no reader in `src/` at all
   today.
1a. **`tests/data/demo_rocket.toml` is internally inconsistent**: `reference_area = 0.02` against
   `reference_diameter = 0.05`, whose true area is `π/4 · 0.05² = 1.9635e-3` — a factor of 10.2.
   `tests/unit/config/test_rocket.py`'s inline dict (`0.02` against `0.15`, true area `1.767e-2`)
   is off by 13%. D1's cross-check validator therefore **does** force a fixture edit, which the
   "no TOML breakage" expectation did not anticipate. §4.4 specifies the fix and why it changes no
   existing expected number.
2. **`tools/check_model_docs.py::model_family_dirs_in_src` uses `iterdir()`, not `rglob()`** — it
   scans only direct children of `models/`. A nested `models/aerodynamics/openrocket/` package
   therefore does **not** demand a `dev/docs/latex/models/openrocket.tex`. No new family file.
3. **`aerodynamics.tex` currently carries no `\label{eq:...}` at all.** Every equation added by
   this stage must come with a label *and* an `Implements:` line in the implementing module, or
   assertion 2 of the doc checker fails. Marker spans are positional (label → next label of any
   kind), so a `\notsim{}` only exempts a label when it sits *after* that label (§11.5).
4. **`AtmosphereState` already carries `ambient_temperature`** (`isa.py` fills it). Sutherland's law
   is therefore a pure function of a field that already exists — **no `protocols.py` change is
   needed to get viscosity**, which is what keeps option C's "no seam change" promise intact (§6.1).

---

## 2. Explicitly out of scope

Stated as hard boundaries so a ticket that drifts into one of them is wrong, not ambitious.

| Out of scope | Why, and where it is recorded |
|---|---|
| **Live Reynolds number / integration option B** | Q3: fixed reference altitude now. `flight.py` already evaluates the atmosphere at one fixed altitude (`Site.elevation`), so a fixed-`Re` table loses nothing *today*. Recorded as technical debt in §13; promoting the subpackage to a registered live `AeroModel` is a separate future stage requiring a `FlowState`/`protocols.py` change. |
| **A full OpenRocket-style arbitrary component tree** | Q7: narrow fixed component list only (§4). No recursive stages, no pods, no multiple fin sets, no inner tubes, no shoulders-on-nose. |
| **Every angle-of-attack term** | M1 is `angle_of_attack = 0.0` identically. Excluded: Galejs body lift (3.26)/(3.27), the `sin(α)/α` factor of (3.19), the AoA axial-drag scaling of §3.4.7 (whose coefficients the thesis does not even print), supersonic fin `C_{N\alpha}` (3.41)–(3.49) with its `K_2 α + K_3 α²` terms, and pitch damping (3.57)–(3.59). All are M2/M3. |
| **The MATLAB Mach 0.1–0.7 block** | Q5: discarded entirely, not ported as an alternate source. It is a Hoerner/Mandell-lineage correlation set, a different method with a printed discontinuity at the join (`openrocket-aero-proposal.md` §6.1). |
| **The MATLAB angle-of-attack drag block** | `openrocket-aero-proposal.md` §6.2: induced drag with `e_w = 0.75`, an Allen–Perkins `sin³α` cross-flow term, and a normal-force slope used as a drag coefficient. No techdoc basis at all. Not ported, not in M2 either — M2 ports §3.4.7 from the thesis instead. |
| **Fin–body interference *drag* and fin-tip vortex drag** | Excluded **by the method itself** (thesis §3.4 opening). The MATLAB adds them back (`CDINT`); the port must not. |
| **Laminar / transitional boundary layer** | The thesis assumes fully turbulent everywhere and reports <5% apogee difference against the partially-laminar variant. No laminar option is offered. |
| **Normal force entering the equations of motion** | `C_Z` is computed and carried as it already is today; no force consumes it. D7 of `architecture-stage1.md`, reaffirmed. |
| **Moment coefficients other than static margin** | `C_{m_\alpha}`, `C_{m_q}` stay `\restodo` in the paper. Static margin is a *diagnostic number*, not a moment term. |
| **Deleting or rewriting `barrowman.py`** | Option A was rejected. `barrowman.py` stays as-is; the new normal-force module is its strict superset and is cross-tested against it (§12.4). Re-framing/deprecating it is a later decision. |

---

## 3. The fixed premises (Q1–Q8, resolved by the user)

These are **settled** and must not be re-opened by any ticket. Each row names the section of this
document that carries the consequence.

| # | Question | Resolution | Consequence |
|---|---|---|---|
| Q1 | Stoney `C_3` nose-drag data, not printed in the thesis | Use the real tables from OpenRocket's `SymmetricComponentCalc.java` (NASA TR-R-100, NTRS 19630004995, p.16) — **not** the MATLAB's unverified 9-point table | §7.3; all nine tables are already transcribed in `stoney-c3-research-notes.md` §1 — **no fetch dependency blocks the developer**, see §7.3's provenance note |
| Q2 | Static margin at M1 — in or deferred? | **In.** Which pulls `mass.tex`'s uncoded `x_m(t)` into this same spec as a real deliverable | §9, tickets RP-029/RP-030 |
| Q3 | Fixed `Re` vs live `Re` | **Fixed**, single reference altitude/atmosphere (option C). Live `Re` is recorded technical debt | §6, §13 |
| Q4 | `A_base` in (3.88) for a boattail | **Annulus** `π/4 (d_1² − d_2²)`, confirmed against `BarrowmanCalculator.calculateBaseDrag` and `SymmetricComponentCalc`'s own `frontalArea = π·|r_fore² − r_aft²|` | §7.4, §7.6 |
| Q5 | The MATLAB Mach 0.1–0.7 block | **Discarded entirely.** Not an alternate source, not a secondary tier | §2 |
| Q6 | `d_ref` / `S_ref` | **Computed** from the supplied geometry — maximum body diameter, the thesis's own caliber definition — never per-vehicle hardcoding inside a model. The geometry-derived value is the authority for every computation; the existing `Rocket` fields survive as *declarations that must agree with it* (decision D1, resolved: cross-check validator) | §4.2, §4.4, §14 D1 |
| Q7 | Geometry schema | **Narrow fixed component list**: exactly the component types in the three MATLAB vehicles plus `demo_rocket.toml`, in a fixed ordered structure. Replaces `Rocket.geometry: dict[str, float]` | §4 |
| Q8 | Validation oracle | The user will independently produce `.ork` files in real OpenRocket. Nothing to do now **except** structure the fixtures so expected values can be swapped from "our own transcription" to real `.ork` output without restructuring the tests | §12.5 |

---

## 4. Vehicle geometry schema

Replaces `Rocket.geometry: dict[str, float]` (`config/rocket.py:23`), which — as
`openrocket-aero-proposal.md` §7 and §9/P1 put it — cannot express an ordered list of
heterogeneous components. New module: **`src/rocket_physics/config/geometry.py`** (L0, pydantic
`ConfigModel`, JSON/TOML-round-trippable per §5.1's rules: no callables, no arrays, no paths).

### 4.1 Component models

A **fixed ordered structure**, not a list and not a tree. Seven slots, three mandatory:

```
nose  →  forward_tube  →  [mid_transition]  →  [aft_tube]  →  [tail_transition]
                              + fins (mandatory, positioned by station)
                              + [launch_lug]
```

```python
# config/geometry.py  (shapes shown; field docs and validators in the module itself)

NoseShape = Literal["conical", "ogive", "ellipsoid", "power", "parabolic", "haack"]
FinProfile = Literal["square", "rounded", "airfoil"]

class NoseCone(ConfigModel):
    length: float                      # l, m, > 0
    base_diameter: float               # m, > 0 — A(l) of (3.19); need NOT equal d_ref
    shape: NoseShape
    shape_parameter: float = 0.0       # κ (ogive) / n (power) / k (parabolic) / C (haack); 0..1
    joint_angle_deg: float = 0.0       # φ of (3.86); 0 = smooth tangential joint → C_D,M=0 = 0

class BodyTube(ConfigModel):
    length: float                      # m, > 0
    diameter: float                    # m, > 0

class Transition(ConfigModel):
    length: float                      # l, m, >= 0
    fore_diameter: float               # d_f, m, > 0
    aft_diameter: float                # d_b, m, > 0
    shape: NoseShape = "conical"       # only consulted when this is a shoulder (§7.4)
    shape_parameter: float = 0.0
    # shoulder vs boattail is DERIVED, never declared: aft > fore → shoulder, aft < fore → boattail

class FinSet(ConfigModel):
    count: int                         # N, >= 1
    root_chord: float                  # c_r, m, > 0
    tip_chord: float                   # c_t, m, >= 0
    semispan: float                    # s, m, > 0 (root to tip, not total span)
    sweep_length: float                # leading-edge sweep distance, m, >= 0
    thickness: float                   # t, m, > 0
    profile: FinProfile
    station: float                     # root leading edge, m aft of the nose tip, >= 0
    # body radius at the root (r_t) is DERIVED from the component stack at `station`

class LaunchLug(ConfigModel):
    count: int                         # >= 1 (rail buttons: one entry, count = number of buttons)
    outer_diameter: float              # d / 2 r_ext, m, > 0
    inner_diameter: float = 0.0        # 2 r_int, m, >= 0 (0 = solid pin/button)
    length: float                      # l, m, > 0

class VehicleGeometry(ConfigModel):
    nose: NoseCone
    forward_tube: BodyTube
    mid_transition: Transition | None = None
    aft_tube: BodyTube | None = None
    tail_transition: Transition | None = None
    fins: FinSet
    launch_lug: LaunchLug | None = None
    surface_roughness_m: float = 20e-6   # R_s, thesis Table 3.2 "aircraft mass-production paint"
```

Rationale for each judgment call:

- **`base_diameter` on the nose, separate from `d_ref`.** The three MATLAB vehicles prove this is
  not pedantry: `LIFT/cles_calc_lift_increaseD.m` computes `CN_N = 2*(0.08/0.103)² = 1.206`, not
  `2`. `barrowman.py`'s hard-wired `_NOSE_SLOPE = 2.0` is only right when the nose base *is* the
  maximum diameter. (3.19) needs the two areas, not an assumption.
- **`shape` + `shape_parameter` rather than one enum per shape-and-parameter.** This is exactly
  OpenRocket's own `Shape` enum + parameter arrangement, and the parameter is what selects/blends
  the Stoney tables (§7.3). Ranges per shape are validated in `geometry.py`, listed in §7.3.
- **`joint_angle_deg` default 0.** (3.86) is `0.8 sin²φ`; a smooth tangential joint gives exactly
  zero, which is the normal case and what the MATLAB assumes implicitly.
- **`station` on the fin set, not a derived "at the aft end".** All three MATLAB vehicles put the
  fins on the aftmost tube but none of them states where, and `barrowman.py` today takes
  `fin_station` from the caller. Making it an explicit field is the only honest option; §12.3
  records that the lift scripts give no station at all, so `x_cp` has no MATLAB oracle.
- **`surface_roughness_m` on the geometry, not on a model config.** `R_s` is a property of the
  built vehicle's finish (thesis Table 3.2), exactly like a diameter.
- **No `Transition.kind` field.** Shoulder vs boattail is a *consequence* of two diameters, and
  the two cases take different drag formulas (§7.4). Letting a user declare a "boattail" whose aft
  diameter is larger would create a contradiction the code would then have to arbitrate.

### 4.2 Derived properties (Q6)

Every quantity the build-up needs that is *implied* by the geometry is a property on
`VehicleGeometry`, computed, never stored and never configured. This is the mechanism that makes
`d_ref` automatically correct for any rocket.

**These properties are the authority.** Every function in `models/aerodynamics/openrocket/` takes
a `VehicleGeometry` and reads `geometry.reference_area` / `geometry.reference_diameter` — it never
takes a `Rocket` and never reads `Rocket.reference_area`. Under D1's resolution the `Rocket` fields
still exist, but they are *declarations cross-checked against these properties* (§4.4), not inputs
to any computation. A model that read the config field instead would reintroduce exactly the
`openrocket-aero-proposal.md` §6.8 bug class.

| Property | Definition | Used by |
|---|---|---|
| `body_components` | the ordered tuple of present body components (nose, tubes, transitions), skipping `None` slots | everything below |
| `max_body_diameter` | `max` over every component's diameters (nose base, tube diameters, transition fore/aft) | `d_ref` |
| `reference_diameter` | `= max_body_diameter` — the thesis's caliber definition (§3.1.3, p.20) | `d_ref` everywhere |
| `reference_area` | `π/4 · reference_diameter²` | `S_ref` everywhere |
| `total_length` | sum of all body-component lengths (fins excluded — the MATLAB's `Lt`, "body length without the fin overhang") | `f_B`, `Re`, `R_crit` |
| `fineness_ratio` | `total_length / max_body_diameter` = `f_B` | (3.85) form factor |
| `nose_fineness_ratio` | `nose.length / nose.base_diameter` = `f_N` | (B.9) exponent, (B.3) |
| `base_diameter` | aft-most diameter of the last body component | (3.94) base drag |
| `wetted_area_body` | Σ over body components: nose by quadrature (§5.2 `shapes.py`), tube `π d L`, transition as a frustum `π (d_f + d_b)/2 · l_slant` | (3.85) |
| `wetted_area_fins` | `2 · N · (c_r + c_t)/2 · s` (both sides, per (3.85)'s own `A_wet,fins`) | (3.85) |
| `fin_frontal_area` | `N · t · s` (the reference area of (3.93)) | (3.93) |
| `mean_aerodynamic_chord` | `c̄ = (c_r + c_t)/2` for a trapezoidal fin | (3.85) fin thickness factor |
| `fin_root_radius` | `body_radius_at(fins.station)` | (3.56) `K_T(B)` |
| `body_radius_at(x)` | piecewise over the component stack; linear inside a transition, `r(x)` from `shapes.py` inside the nose | fin root radius, diagnostics |
| `leading_edge_sweep_angle` | `Γ_L = atan(sweep_length / semispan)` | (3.91) |
| `midchord_sweep_angle` | `Γ_c = atan((sweep_length + (c_t − c_r)/2) / semispan)` | (3.40) |
| `fin_area` | `A_fin = (c_r + c_t)/2 · s` (one fin, one side) | (3.40) |

### 4.3 Validation rules

Enforced by `model_validator(mode="after")` on `VehicleGeometry`, each with its own test:

1. **`nose.base_diameter == forward_tube.diameter`** (exact equality is wrong for floats — use a
   relative tolerance from `tests/tolerances.py`'s `FLOAT_EPSILON` family mirrored as a module
   constant in `geometry.py`; a nose that does not meet its tube is a build error, not a step).
2. **Transition continuity.** `mid_transition.fore_diameter` must match `forward_tube.diameter`;
   `aft_tube.diameter` must match `mid_transition.aft_diameter`. **`tail_transition.fore_diameter`
   is deliberately NOT required to match the preceding component** — per **D3, resolved as option
   A**, a rearward step-down there is legal and is charged an OpenRocket-faithful annulus
   `base_step` drag term (§7.6). This is what lets the MATLAB's `v2d` vehicle (tube `0.059` m into
   a tail cone whose fore diameter is `0.0572` m) be expressed exactly as its script writes it. A
   *forward*-facing step (fore diameter **larger** than the preceding component) remains a
   validation error — there is no drag model for it.
3. **Slot coherence.** `aft_tube` requires `mid_transition` (a second tube with no transition into
   it would be a diameter step); `tail_transition` requires at least `forward_tube`.
4. **`fins.station` must lie on a body component**, and `fins.station + fins.root_chord` must not
   exceed `total_length` (fins hanging off the tail are a geometry error).
5. **`fins.tip_chord <= fins.root_chord`** is *not* enforced (reverse-taper fins are legal).
   `fins.count >= 1`.
6. **`launch_lug.inner_diameter < launch_lug.outer_diameter`.**
7. **Shape-parameter ranges** per shape (§7.3's table); out-of-range is a validation error, not a
   clamp.

### 4.4 Migration: `Rocket` field changes and blast radius

Current `config/rocket.py`:

```python
class Rocket(ConfigModel):
    dry_mass: float; reference_area: float; reference_diameter: float
    length: float; cg_dry: float; inertia_dry: dict[str, float]; geometry: dict[str, float]
    aero: AeroSelection
```

Target, per decision **D1 as resolved by the user (option C — keep the fields, cross-check them)**:

```python
class Rocket(ConfigModel):
    dry_mass: float = Field(gt=0.0)
    reference_area: float = Field(gt=0.0)      # KEPT, mandatory, user-settable
    reference_diameter: float = Field(gt=0.0)  # KEPT, mandatory, user-settable
    length: float = Field(gt=0.0)              # KEPT, mandatory, user-settable
    cg_dry: float = Field(ge=0.0)              # x_s, the inert-mass station — now has a consumer (§9)
    inertia_dry: dict[str, float] = {}         # unchanged (inertia work is not in this stage)
    geometry: VehicleGeometry                  # was dict[str, float] — the only breaking retype
    aero: AeroSelection

    @model_validator(mode="after")
    def _check_declared_references_match_geometry(self) -> "Rocket":
        """The declared reference quantities must agree with what `geometry` implies. The
        geometry is the authority (§4.2); these fields are a declaration, and a disagreement is
        a build error, not something to silently prefer one side of."""
        # compares, within REFERENCE_CONSISTENCY_RTOL:
        #   reference_diameter  vs  geometry.reference_diameter   (max body diameter)
        #   reference_area      vs  geometry.reference_area       (π/4 d²)
        #   length              vs  geometry.total_length
        # error message names the field, the declared value, the geometry-derived value and
        # which component sets the maximum diameter.
```

- **Tolerance:** one module constant, `REFERENCE_CONSISTENCY_RTOL = 1e-6` in `config/geometry.py`
  (not in `tests/tolerances.py` — that file is for test tolerances; this is production validation).
  `1e-6` is representation/round-trip slop only, deliberately **not** a modelling allowance: the
  error class this validator exists to catch is the 8 cm vs 10.3 cm confusion of
  `openrocket-aero-proposal.md` §6.8, which is a 66% discrepancy. A user who wants to declare a
  rounded number must round the geometry too.
- **Failure mode:** `ValidationError` at load (fail loudly), not a warning. Consistent with the
  rest of `config/`.
- **Who reads what:** `simulations/flight.py` keeps reading `Rocket.reference_area`; the whole
  `openrocket/` subpackage reads `geometry.reference_area`. The validator is what guarantees those
  are the same number.

Blast radius — verified by grep over `src/` and `tests/`, not assumed:

| File | Change |
|---|---|
| `config/rocket.py` | `geometry` retyped; one `model_validator` added; the three reference fields **unchanged**; docstring rewritten (its current text explicitly justifies the schemaless dict and is now wrong) |
| `config/geometry.py` | **new** (incl. `REFERENCE_CONSISTENCY_RTOL`) |
| `simulations/flight.py` | **none.** Untouched trivially — the field it reads still exists. |
| `models/aerodynamics/barrowman.py` | **none.** Its parameter is a `Mapping[str, float]`, not a `Rocket`; nothing in `src/` calls it. |
| `tests/data/demo_rocket.toml` | `geometry = {...}` becomes a `[rocket.geometry.*]` block; `reference_diameter` corrected for self-consistency (see below); `reference_area` and `length` **unchanged** (§12.2) |
| `tests/unit/config/test_rocket.py` | its inline dict gains `geometry=` and a self-consistent `reference_diameter`; new tests: the validator **accepts** a matching declaration and **rejects** a mismatching one, per field |
| `tests/unit/config/test_scenario.py`, `test_dispersion.py`, `tests/unit/types/test_simulation_result.py`, `tests/unit/simulations/test_flight.py` | any inline `Rocket(...)` construction gains a `geometry=`; the three reference fields stay as they are; `_aero_drag_from_models` tests pass `reference_area=0.02` directly and are unaffected |

**The one thing D1 option C does break, which was not anticipated when the option was chosen.**
The existing fixtures are internally inconsistent and the new validator rejects them:

| Fixture | Declared | True `π/4 d²` | Error |
|---|---|---|---|
| `tests/data/demo_rocket.toml` | `area 0.02`, `diameter 0.05` | `1.9635e-3` | **10.2×** |
| `tests/unit/config/test_rocket.py` inline dict | `area 0.02`, `diameter 0.15` | `1.7671e-2` | 13% |

So a fixture edit is unavoidable; the only question is *which* field moves. **Recommended: move
`reference_diameter`, keep `reference_area`.** Set `reference_diameter = 0.15957691` (`= sqrt(4·0.02/π)`)
and give the demo geometry a maximum body diameter of the same value. Rationale: `reference_area` is
the **only** one of the three that any code path reads, so leaving it at `0.02` keeps every existing
drag force, trajectory and golden/analytic expectation numerically identical — the migration provably
changes no existing number. The alternative (set `area = 1.9635e-3`, keep `diameter = 0.05`) is
physically prettier but changes drag by 10.2× in every test that runs the full demo scenario
(`test_flight.py`, `test_api.py`, and any golden), which is a large, unrelated diff to review.
`demo_rocket.toml`'s own header already says its dimensions are "plausible but not meant to model
anything real", so the ugly diameter costs nothing. **If the user prefers the physically-pretty fix,
say so before RP-017 starts** — it is a one-line change in the ticket plus whatever expected values move.

---

## 5. Module layout

### 5.1 Directory tree

```
src/rocket_physics/
  config/
    geometry.py                      NEW  — §4: VehicleGeometry + components + derived properties
    rocket.py                        EDIT — §4.4
  models/
    atmosphere/
      viscosity.py                   NEW  — §6.1: Sutherland's law, pure function of temperature
    aerodynamics/
      barrowman.py                   UNCHANGED (kept; cross-tested against the new module)
      linearized.py                  UNCHANGED
      tabulated.py                   UNCHANGED
      openrocket/                    NEW subpackage — pure source, un-registered, not an AeroModel
        __init__.py                       the only public surface (§5.3)
        shapes.py                         r(x), wetted area, enclosed volume for every NoseShape
        flow.py                           FlowReference: ρ, a, μ, Re(Ma), β  (§6.2)
        stagnation.py                     (B.1)/(B.2) q_stag/q and C_D,stag
        stoney_data.py                    the nine NASA TR-R-100 C_3 tables + shape→table mapping
        nose_wave.py                      (3.86)/(3.87)/(B.3)–(B.9) nose pressure drag
        transitions.py                    (3.88) boattail + shoulder-as-nose-cone (§7.4)
        friction.py                       (3.77)–(3.85) skin friction
        fins_drag.py                      (3.89)–(3.93) fin leading/trailing edge pressure drag
        base.py                           (3.94) base drag + inter-component annulus steps
        parasitic.py                      (3.95)/(3.96) launch lugs / rail buttons
        buildup.py                        (3.97) assembly → DragBreakdown
        normal_force.py                   (3.19)/(3.28)/(3.34)/(3.40)/(3.53)/(3.54)/(3.56)
        tables.py                         adapter feeds (§10)
    mass/
      centre_of_mass.py              NEW  — §9: x_m(t), pure helper (D3 precedent)
  metrics/
    stability.py                     NEW  — §9.3: static_margin diagnostic
```

Layering (`tools/layers.py`, Seam 4): `config/geometry.py` is **L0** — pure data plus arithmetic on
its own fields, importing nothing from `models/`. The `openrocket/` subpackage is **L1** — it may
import `config/geometry.py` (downward) and `models/protocols.py` for the `AtmosphereState` type, and
nothing else from the project. `metrics/stability.py` is L2-ish like the rest of `metrics/`.
Every module in the subpackage is **pure**: no I/O, no module-level mutable state, no shell.

### 5.2 Per-module responsibility and the equations it owns

Each row is one TDD unit. "Owns" means: that module is the only place in `src/` where that
equation appears, and it carries the `Implements:` line for it (§11.5).

| Module | Owns | Signature sketch |
|---|---|---|
| `shapes.py` | the radius profile of each `NoseShape`, and three integrals of it | `radius_at(shape, parameter, length, base_radius, x) -> float`; `wetted_area(...)`, `enclosed_volume(...)`, `planform_area(...)` by `scipy.integrate.quad` (build-time, not hot path) |
| `flow.py` | `Re(Ma)`, `β(Ma)`, the fixed-reference flow state | `FlowReference.from_atmosphere(adapter, altitude, reference_length)`, `FlowReference.explicit(density, speed_of_sound, dynamic_viscosity, reference_length)`; `.reynolds(mach)`, `.beta(mach)` |
| `stagnation.py` | (B.1), (B.2) | `stagnation_pressure_ratio(mach)`, `stagnation_cd(mach)` |
| `stoney_data.py` | the nine `C_3` tables, verbatim; the shape→table/blend mapping | `c3_at(shape, parameter, mach) -> float | None` (`None` = "this shape takes the analytic conical route") |
| `nose_wave.py` | (3.86), (3.87), (B.3)–(B.6), (B.8), (B.9) | `nose_pressure_cd(shape, parameter, fineness, joint_angle, mach)` — referenced to the nose's own frontal area |
| `transitions.py` | (3.88), and the shoulder route's reference-area rescale | `transition_pressure_cd(transition, mach, *, reference_area)` |
| `friction.py` | (3.77)–(3.85) | `skin_friction_coefficient(reynolds, mach, roughness, length)` → `C_fc`; `friction_cd(geometry, flow, mach)` → `C_fric` already at `S_ref` |
| `fins_drag.py` | (3.89)–(3.93) | `fin_pressure_cd(fins, mach, *, reference_area)` |
| `base.py` | (3.94), the motor-area subtraction, and the annulus steps | `base_cd_component(mach)`; `base_cd(geometry, mach, *, motor_exit_area, reference_area)` |
| `parasitic.py` | (3.95), (3.96) | `parasitic_cd(lug, mach, *, reference_area)` |
| `buildup.py` | (3.97) | `drag_buildup(geometry, flow, mach, *, burning) -> DragBreakdown` |
| `normal_force.py` | (3.19), (3.28), (3.29), (3.34), (3.40), (3.53), (3.54), (3.56) | `normal_force_coefficients(geometry, mach) -> NormalForceBreakdown` |
| `tables.py` | nothing physical — only packaging (§10) | `build_tabulated_aero_config`, `build_linearized_aero_config`, `build_stability_diagnostics` |

### 5.3 Public surface

`models/aerodynamics/openrocket/__init__.py` re-exports exactly these names; everything else is
internal and may be refactored without notice:

```python
__all__ = [
    "FlowReference",
    "DragBreakdown", "drag_buildup",
    "NormalForceBreakdown", "normal_force_coefficients",
    "build_tabulated_aero_config", "build_linearized_aero_config",
    "build_stability_diagnostics",
]
```

The subpackage is **not** registered in `models/registry.py` and has **no** `AeroModel`-shaped
class — the same seam decision the user already approved for `barrowman.py` (`architecture-stage2.md`
§22 D3). `models/README.md` gains one paragraph saying so.

---

## 6. Flow reference and Reynolds number

### 6.1 Sutherland viscosity placement

`atmosphere.tex` §model:atmosphere:viscosity carries Sutherland's law as a *reserved* formula whose
`\restodo` asks "settle whether any planned coefficient model is Reynolds-dependent". **This stage
is the consumer**, so the `\restodo` is resolved by building it (§11.3).

Placement: **`models/atmosphere/viscosity.py`, a pure module-level function** — not a new field on
`AtmosphereState`, not a new protocol method.

```python
def dynamic_viscosity(temperature: np.ndarray) -> np.ndarray:
    """μ(T) = β T^{3/2} / (T + S), Sutherland's law.  Implements: eq:atmosphere:viscosity"""
```

Why not an `AtmosphereState` field: `ambient_temperature` is **already** in `AtmosphereState`
(`isa.py` fills it), and viscosity is a pure function of it with no adapter-specific freedom. A new
optional field would mean every adapter decides whether to fill it, for no gain, and would touch
`protocols.py` — which option C promises not to. **Implement the paper's own form**, which `atmosphere.tex` §model:atmosphere:viscosity already
prints: `μ(T) = μ_ref (T/T_ref)^{3/2} (T_ref + S)/(T + S)` with `μ_ref = 1.716e-5` Pa·s,
`T_ref = 273.15` K, `S = 110.4` K (the documented USSA-1976 erratum is already resolved there).
Constants go in `constants.py` beside the existing ISA ones
(`SUTHERLAND_REFERENCE_VISCOSITY_PA_S`, `SUTHERLAND_REFERENCE_TEMPERATURE_K`,
`SUTHERLAND_CONSTANT_K`), matching `\S sec:appendix:constants:atmosphere`.

**Already checked, so no ticket needs to re-check it:** the MATLAB's `mu = 1.458e-6·T^1.5/(T+110.4)`
is the *same law in collapsed form* — `β = μ_ref (T_ref + S)/T_ref^{3/2} = 1.716e-5 · 383.55 /
273.15^{3/2} = 1.4581e-6`, agreeing with the MATLAB's `1.458e-6` to ~7e-5 relative. The two forms
cannot pull a cross-check apart at any tolerance this project uses; the paper's form wins on
provenance. (`FlowReference.explicit` exists for a different reason — an `.ork` oracle's own
atmosphere, §12.5 — not to paper over this.)

### 6.2 `FlowReference`

```python
@dataclass(frozen=True)
class FlowReference:
    density: float              # ρ at the reference altitude
    speed_of_sound: float       # a
    dynamic_viscosity: float    # μ
    reference_length: float     # L — the body length (geometry.total_length), the thesis's own
                                #     Re length scale; the MATLAB's `Lt`

    @classmethod
    def from_atmosphere(cls, atmosphere: AtmosphereModel, altitude: float,
                        reference_length: float) -> "FlowReference": ...
    @classmethod
    def explicit(cls, *, density, speed_of_sound, dynamic_viscosity,
                 reference_length) -> "FlowReference": ...

    def reynolds(self, mach: np.ndarray) -> np.ndarray:   # ρ·(Ma·a)·L/μ
    def beta(self, mach: np.ndarray) -> np.ndarray:       # sqrt(|Ma² − 1|)   (3.13)
```

Two constructors by design, and this is load-bearing for Q8:

- `from_atmosphere` is the production path: an `AtmosphereModel` (the ISA tier, which fills
  `ambient_temperature` and `speed_of_sound`) evaluated at one altitude. Raises `ModelError` if the
  adapter returns `None` for `ambient_temperature` or `speed_of_sound` — i.e. `ConstantAtmosphere`
  cannot be used here, and says so loudly instead of producing `NaN` drag.
- `explicit` is the **fixture/oracle path**: an oracle (the MATLAB scripts now, an `.ork` file
  later) comes with its own atmosphere. Pinning ρ, a, μ makes the cross-check a test of the drag
  method rather than of two atmosphere models agreeing. §12.5 relies on this.

Fixed-`Re` consequence, stated once so no ticket re-discovers it: `C_X0` is produced as a function
of Mach **at one altitude**. §13 records the debt.

---

## 7. The drag build-up, term by term

Equations are cited by the thesis's own numbers; the full statement of each is in
`openrocket-aero-proposal.md` §2 and §4 — **the developer reads that section, not `techdoc.pdf`.**
This section fixes interfaces, reference areas and the decisions the thesis leaves open.

### 7.1 Breakdown dataclass

The build-up returns a **per-term breakdown**, not a scalar total. Three reasons: every term is
independently testable; the MATLAB's own printed table is per-term (`CD_fric CD_nose CD_base
CD_finP CD_LL CD0`), so the cross-check can be term-by-term; and the base-step term (§7.6) must be
separately visible for D3.

```python
@dataclass(frozen=True)
class DragBreakdown:
    mach: np.ndarray
    friction: np.ndarray            # C_fric            (3.85)
    nose_pressure: np.ndarray       # C_nose            (3.86)/(3.87)/App.B
    transition_pressure: np.ndarray # C_trans           (3.88) + shoulder route
    base: np.ndarray                # C_base            (3.94), aft-most area, motor subtracted
    base_step: np.ndarray           # inter-component annulus steps (D3; zero on a clean vehicle)
    fin_pressure: np.ndarray        # C_fin,press       (3.89)–(3.93)
    parasitic: np.ndarray           # C_parasitic       (3.95)/(3.96)
    @property
    def total(self) -> np.ndarray: ...      # (3.97) — the sum, = C_X0 = C_D0 = C_A0 at α = 0
```

**Every term is already rescaled to `S_ref`** when it enters the breakdown. Per-component
coefficients referenced to a component's own frontal area (the thesis's `•` subscript) never leave
their owning module. `openrocket-aero-proposal.md` §1 calls this out as "the single most common
place to introduce a silent factor error" — so each module's docstring must state which area its
return value is referenced to, and each module's tests must assert the rescale explicitly.

### 7.2 Skin friction — `friction.py`

(3.78)–(3.81) base coefficient by Reynolds regime, (3.82)–(3.84) compressibility correction, (3.85)
conversion to `S_ref`. Three decisions the thesis/MATLAB leave open, resolved here:

1. **No transonic blend.** The MATLAB's `ormach_blend` linearly blends the subsonic and supersonic
   corrections over `0.9 ≤ Ma ≤ 1.1`; the thesis switches at `Ma = 1`. **Follow the thesis:
   switch.** (`openrocket-aero-proposal.md` §6.5 flags the blend as the MATLAB author's own
   addition.) The resulting kink at `Ma = 1` is real and expected; a test asserts the switch
   happens exactly at 1.0 and that no smoothing is applied.
2. **The roughness-limited floor rule.** After (3.84): the corrected roughness-limited value is
   not used if it would fall below the corresponding turbulent value → `C_fc = max(rough, turb)`
   in the roughness-limited regime. The MATLAB does this correctly; keep it, test it.
3. **`R_crit` and the roughness regime are evaluated per Mach** (because `Re` is), while `R_crit`
   itself (3.79) depends only on `R_s/L` — compute it once, compare per Mach.

Output is already at `S_ref` by construction (3.85): it is the one term with no explicit area
ratio.

### 7.3 Nose pressure drag and the Stoney tables (Q1) — `nose_wave.py`, `stoney_data.py`

Route selection by shape, matching OpenRocket's own `calculateNoseInterpolator` switch:

| `shape` | `shape_parameter` meaning / range | Route |
|---|---|---|
| `conical` | unused | analytic (B.3)–(B.6); no Stoney table (confirmed in OR source) |
| `ogive` | κ ∈ [0, 1] | analytic conical curve × `0.72 (κ − 0.5)² + 0.82` (B.8). **The 0.82 belongs to ogives only** — `openrocket-aero-proposal.md` §6.4: the MATLAB misapplies it to a Haack nose. |
| `ellipsoid` | unused | `ellipsoidInterpolator` directly, then (B.9) |
| `power` | n ∈ [0, 1] | piecewise-linear in n between: blunt (n→0) → `x14` (0.25) → `x12` (0.5) → `x34` (0.75) → conical (1) |
| `parabolic` | k ∈ [0, 1] | piecewise-linear in k between: conical (0) → `parabolic12` (0.5) → `parabolic34` (0.75) → `parabolic` (1) |
| `haack` | C ∈ [0, 1/3] | piecewise-linear in `p = 3C` between `vonKarman` (C = 0) and `lvHaack` (C = 1/3) |

Then (B.9): `C_D•,pressure = C_0 · (C_3/C_0)^{log_4(f_N + 1)}` with `C_0 = stagnation_cd(Ma)` from
(B.2). Below the first Mach point of the selected table, (3.87)'s power law `a·Ma^b + C_D,M=0` is
fitted to match the table's value and slope at that first point (the MATLAB does exactly this and
it traces cleanly to (3.87)); the degenerate `C_3(Ma_first) = 0` case — which every table except
`ellipsoid`/`x14` has — must return `0` below `Ma_first` rather than divide by zero. Above the
table's last point, hold the last value (OpenRocket's `LinearInterpolator` is flat-extrapolating;
the `ellipsoid` table's own comment says `/* constant */`).

`(3.86)`'s `0.8 sin²φ` joint term is added as a Mach-independent constant and, per the thesis, is
**not** Prandtl-corrected and is valid only at low subsonic speed — the module docstring must say so.

**Q1 provenance status — no blocking dependency.** `stoney-c3-research-notes.md` §1 contains **all
nine tables with every numeric point**, the verbatim NASA TR-R-100 citation comment, the shape→table
switch, `calculateStagnationCD`, and the (B.9) implementation. Nothing needs fetching to write
`stoney_data.py`. Two residual caveats, both recorded in the module docstring rather than blocking:

- the tables were quoted from a **javatips.net mirror** of an older `net.sf.openrocket` checkout,
  corroborated but not byte-verified against current `info.openrocket.core` HEAD. Optional
  hardening: re-fetch `core/src/main/java/info/openrocket/core/aerodynamics/barrowman/SymmetricComponentCalc.java`
  via Firecrawl / `raw.githubusercontent.com` and diff the nine arrays. **Not a precondition** — the
  three cross-check vehicles all use `haack`/`C = 0`, i.e. the `vonKarman` table alone;
- the *parameter* blending for `power`/`parabolic`/`haack` ("interpolated between, in order of
  increasing n") is the research agent's reading of `calculateNoseInterpolator`, not a verbatim
  quote. Piecewise-linear in the parameter is the implementation; a test pins the endpoint
  behaviour (parameter exactly at a breakpoint reproduces that table exactly), which is the part
  the fixtures actually exercise.

### 7.4 Transitions: shoulder vs boattail (Q4) — `transitions.py`

The thesis treats the two **asymmetrically**; this is the user's original question and the single
most error-prone part of the port.

**Shoulder (`aft_diameter > fore_diameter`).** Run the *whole* nose-cone machinery of §7.3 —
selected by the transition's own `shape`/`shape_parameter` and its own fineness ratio
`f = length / (aft_diameter − fore_diameter)` — and reference it to the **area difference**
`π/4 (d_b² − d_f²)`. Two requirements the MATLAB's hand-built flare branch gets wrong
(`openrocket-aero-proposal.md` §6.6) and this port must get right:

- the `0.82` ogive factor must **not** appear unless `shape == "ogive"`;
- the supersonic branch must use the same `Ma = 1 … 1.3` interpolation the subsonic branch uses, not
  jump straight to (B.4).

**Supersonic validity flag.** The thesis calls its own shoulder assumption "somewhat dubious at
supersonic velocities" and OpenRocket raises a user-visible warning. The port carries this forward:
`transition_pressure_cd` returns, alongside the coefficient array, a boolean
`supersonic_shoulder_extrapolation` flag (or the module exposes
`has_supersonic_shoulder_warning(geometry, mach)`), surfaced on `DragBreakdown` as a `warnings:
tuple[str, ...]` field. **Silent extrapolation is not acceptable** — but neither is raising, since
the run is still the best available estimate.

**Boattail (`aft_diameter < fore_diameter`).** (3.88):

```
C_D•,pressure = (A_base / A_boattail) · C_D•,base · f(γ),     γ = l / (d_1 − d_2)
f(γ) = 1  (γ < 1);  (3 − γ)/2  (1 ≤ γ < 3);  0  (γ ≥ 3)
```

with **`A_base` = the annulus `π/4 (d_1² − d_2²)`** (Q4, confirmed against OpenRocket's own
`frontalArea = π·|r_fore² − r_aft²|` and `calculateBaseDrag`'s annulus formula), `C_D•,base` from
(3.94), and the whole thing then rescaled to `S_ref`. The `A_base/A_boattail · 1/S_ref` chain
collapses algebraically to `f(γ) · C_D,base · π/4 (d_1² − d_2²) / S_ref`, which is exactly what the
MATLAB computes; implement it in that collapsed form and say so in a comment, so a later reader
does not "fix" the missing `A_boattail` into being wrong.

`γ ≥ 3` → **exactly zero**. Worth knowing before writing the fixtures: **both** transitions of the
MATLAB V2 vehicle have `γ > 4`, so V2's entire `transition_pressure` term is zero. That is a
correct, and a weak, cross-check — §12.3 says so rather than letting it look like a pass.

### 7.5 Fin pressure drag — `fins_drag.py`

(3.89) rounded leading edge (three Mach branches), (3.90) square leading edge `= C_D,stag`, (3.91)
sweep correction `× cos²Γ_L`, (3.92) trailing edge (`square → C_D,base`, `rounded → ½ C_D,base`,
`airfoil → 0`), (3.93) total referenced to the **fin frontal area `N · t · s`**, then rescaled to
`S_ref`.

Fin *thickness* drag does **not** appear here — it is already carried by (3.85)'s
`(1 + 2t/c̄)` factor (thesis §3.4.4 opening). A comment must say so, because the omission looks
like a bug.

Profile mapping is total, matching the MATLAB's `switch finProfile`:
`square → (C_D,stag, C_D,base)`, `rounded → (C_D,LE_rounded, ½ C_D,base)`,
`airfoil → (C_D,LE_rounded, 0)`.

### 7.6 Base drag and inter-component steps — `base.py`

Two distinct things, which the research notes show OpenRocket itself computes in two places:

1. **Terminal base drag** — `C_D,base(Ma)` from (3.94) (`0.12 + 0.13 Ma²` subsonic, `0.25/Ma`
   supersonic) against the **full disk of the aft-most diameter** minus the thrusting motor's exit
   area: `(π/4 d_base² − A_motor)/S_ref`. This is `BarrowmanCalculator.calculateBaseDrag`'s final
   `if (radius > 0)` block. A base the same size as the motor exit generates no base drag at all.
2. **Inter-component annulus steps** — for any rearward diameter step-down between consecutive
   components that is *not* a modelled transition, `π (r_up² − r_fore²)/S_ref · C_D,base(Ma)`. This
   is the loop body of `calculateBaseDrag`. On a geometry that passes §4.3's continuity rule this
   term is **identically zero**; it exists because of decision **D3** and because it is what
   OpenRocket actually does.

**Burning/coasting switch.** `A_motor` is non-zero only while the motor thrusts, so `C_X0` is a
function of `(Ma, burning)`. Interface: `drag_buildup(..., burning: bool)` and
`build_tabulated_aero_config(..., burning: bool)`. A caller that wants both gets two tables.
Making the table itself two-dimensional in a boolean is rejected (§15): `TabulatedAero` interpolates
over Mach only, and silently interpolating across a boolean would be worse than two explicit tables.
Default for this stage's fixtures: `burning=False` (`A_motor = 0`), matching the MATLAB's
hard-coded coasting case, with `nozzle_exit_area` from `config/motor.py` as the burning value.

### 7.7 Parasitic drag — `parasitic.py`

(3.95) `C_D•,parasitic = max{1.3 − 0.3 l/d, 1} · C_D,stag`, (3.96)
`A = π r_ext² − π r_int² · max{1 − l/d, 0}`, times `count`, rescaled to `S_ref`.

The MATLAB drops the `max{1.3 − 0.3 l/d, 1}` multiplier and substitutes a hand-computed
`S_LL = n·d·h` for (3.96) (`openrocket-aero-proposal.md` §6.5). **Implement the thesis, not the
MATLAB** — and expect the cross-check to differ on this term for exactly that reason, which §12.3
records as a known, explained delta rather than a failure.

### 7.8 Assembly — `buildup.py`

(3.97): `C_X0 = C_fric + C_nose + C_trans + C_base + C_base,step + C_fin,press + C_parasitic`.
No fin–body interference term, no fin-tip vortex term — excluded by the method (§2).

`drag_buildup(geometry, flow, mach, *, burning=False) -> DragBreakdown`, with `mach` an array. The
whole build-up is vectorised over Mach; it is a build-time computation, so clarity beats speed, but
staying in numpy costs nothing and keeps the ensemble-axis convention of the rest of the project.

---

## 8. Normal force, centre of pressure, and the beta extension

Scope here is deliberately narrow: **the numbers only**, as `openrocket-aero-proposal.md` §8.2(a)
argues — `barrowman.py` already produces `c_z_alpha`/`x_cp` and `flight.py` already carries them
into `LinearizedAeroConfig` with no force consuming the result. This stage improves those numbers
and adds the two things the project genuinely lacks; it adds **nothing that multiplies by α**.

In scope — `normal_force.py`:

| Piece | Equation | What changes vs `barrowman.py` today |
|---|---|---|
| Body-component slope | (3.19) at `sin α/α → 1`: `C_{Nα,i} = 2[A(l) − A(0)]/A_ref` | the nose slope stops being hard-wired `2.0`; a nose whose base ≠ `d_ref` now gives `2 (d_nose/d_ref)²` (the MATLAB V3 vehicle's own `1.206`) |
| **Transition terms** | (3.19) signed: `2[(d_b/d_ref)² − (d_f/d_ref)²]` | **new.** Positive for a shoulder, negative for a boattail. This is the one thing the user's LIFT files add over the current code |
| Exact per-component CP | (3.28) `X_B = (l·A(l) − V)/(A(l) − A(0))`, `V` the enclosed volume from `shapes.py` | replaces the cone-only `(2/3) L_n` constant; exact for any smooth axisymmetric shape |
| Fin CP | (3.34) trapezoidal MAC form | **new.** `fin_station` stops being a caller-supplied number for the *CP* (the geometry's `station` still positions the root leading edge; (3.34) gives the offset from it) |
| Fin slope with compressibility | (3.40) with `β = sqrt(1 − Ma²)` inside the radical, × (3.53) `N/2`, × (3.54) interference factor, × (3.56) `K_T(B) = 1 + r_t/(s + r_t)` | **the headline lift change:** `C_{Zα}` and `x_cp` become genuine functions of Mach. `barrowman.py` is the `β = 1` case |
| Component sum | (3.29) slope-weighted mean station | unchanged in form (`aerodynamics.tex` already states it) |
| Fin–fin interference (3.54) | 1.000 (`N ≤ 4`), 0.948 (5), 0.913 (6), 0.854 (7), 0.810 (8), 0.750 (>8) | **new**, a lookup table |

Out of scope here, restating §2 because this is where the temptation lives: Galejs body lift, the
`sin α/α` factor, supersonic fin `C_{Nα}`, the fin-CP aft-shift above `Ma ≈ 0.5` *(see note)*, and
every AoA-dependent term.

**Note on the fin-CP Mach shift (3.35)/(3.36).** `openrocket-aero-proposal.md` §8.3 lists it as
"yes — a Mach dependence, not an AoA one". It is **excluded from this stage** regardless, for one
concrete reason: its interpolating polynomial is defined by six constraints at `Ma = 0.5` and
`Ma = 2` and the supersonic branch is only valid above `Ma = 2`, which is outside the Mach range
(0.1–1.3, extended 3.0) the fixtures cover, and nothing validates it. Recorded as the first item of
the follow-on backlog (§13). `β` in (3.40) *is* in scope — it is a one-symbol change with a direct
effect in the covered range.

Return shape:

```python
@dataclass(frozen=True)
class NormalForceBreakdown:
    mach: np.ndarray
    components: tuple[ComponentNormalForce, ...]   # name, slope(Ma), station(Ma)
    @property
    def c_z_alpha(self) -> np.ndarray: ...         # (3.29) numerator
    @property
    def x_cp(self) -> np.ndarray: ...              # (3.29) slope-weighted mean, m aft of nose tip
```

Keeping the per-component list (not just the two totals) is what makes the lift half testable
term-by-term against the three LIFT scripts, which print per-component values (`CN_N`, `CN_T`,
`CN_TT`, `CN_alpha_F_rad`).

**Sign convention: no negation on the way in.** The thesis is a rocketry source in Barrowman's own
frame (origin at the nose tip, positive `x` aft, positive transverse slope), which is exactly what
`aerodynamics.tex` lines 210–220 specifies. `openrocket-aero-proposal.md` §1 verified this. A ticket
that inserts a sign flip "to match the code" is wrong.

---

## 9. Centre-of-mass travel and static margin

Q2 put this in scope. It is a **mass-family deliverable**, not an aerodynamics one, and it is the
actual blocker that `openrocket-aero-proposal.md` §8.2(b) identified: `mass.tex`
§model:mass:cm is the one uncoded item in the model-coverage audit carrying no `\notsim` marker.

### 9.1 Where it lives

`models/mass/centre_of_mass.py` — a **pure, un-registered helper**, the same seam shape as
`barrowman.py` (`architecture-stage2.md` §22 D3). Not a new protocol, not a registry entry, no
`protocols.py` change. Justification: `x_m(t)` is a diagnostic input to static margin, and M1's RHS
has no moment equation to feed it into; `MassModel.flow_rate` remains the only mass seam a run uses.

### 9.2 Interfaces

`mass.tex`'s equation, with the casing already folded into dry mass (which is what
§model:mass:total's own `\notsim` says the simulator does):

```
x_m(t) = (m_s · x_s + m_prop(t) · x_p(t)) / (m_s + m_prop(t))
```

```python
class CentreOfMassConfig(pydantic.BaseModel):
    inert_mass_kg: float            # m_s = Rocket.dry_mass (casing folded in)
    inert_station_m: float          # x_s = Rocket.cg_dry, aft of the nose tip
    propellant_mass_kg: float       # m_prop(0) = Motor.propellant_mass
    propellant_station_m: float     # x_p, aft of the nose tip = Motor.propellant_station (D4 opt. C)
    burn_time_s: float              # Motor.burn_time

class CentreOfMass:
    """Stateless.  Implements: eq:mass:cm"""
    def station(self, t: np.ndarray) -> np.ndarray: ...
    def propellant_mass(self, t: np.ndarray) -> np.ndarray: ...
```

Decisions baked in:

- **`x_p` is constant in this stage.** `mass.tex` allows a moving `x_p(t)`; nothing in the config
  describes a grain geometry, so inventing a burn-front model would be unfounded. The dominant
  effect — `x_m` moving because `m_prop` depletes — is fully captured. The signature takes a scalar
  today; a moving-station tier is an additive change later (a second config field plus a branch),
  not a redesign. `mass.tex` gains a sentence stating the restriction (§11.2).
- **`m_prop(t)` is the linear-burn depletion** `m_prop(0)·(1 − t/t_b)` clamped to `[0, m_prop(0)]`,
  i.e. the integral of `LinearBurnMass.flow_rate`. It must agree with that adapter exactly — a test
  asserts `-d/dt propellant_mass(t) == LinearBurnMass.flow_rate(t)` on a grid. A thrust-curve-coupled
  variant is deferred with the thrust-depletion work.
- **The propellant station comes from a new explicit field, `Motor.propellant_station`** (D4,
  resolved as option C): the axial station aft of the nose tip, same axis as every other station in
  the project. **`Motor.cg_offset` is left untouched** — its semantics are undocumented in
  `config/motor.py`, it has no consumer, and guessing them would silently bias every static margin.

### 9.3 Static-margin metric

`metrics/stability.py`, pure functions over arrays, in the existing `metrics/` style
(`metrics/flight.py` is `apogee`/`apogee_time`/`rail_exit_speed`):

```python
def static_margin(x_cp: np.ndarray, x_cm: np.ndarray, reference_diameter: float) -> np.ndarray:
    """SM = (x_cp − x_cm)/d_ref, in calibers.  Implements: eq:aero:static-margin"""

def static_margin_history(t, *, x_cp, centre_of_mass, reference_diameter) -> np.ndarray:
    """SM(t) over the burn — the 'does my rocket stay stable as it burns' diagnostic."""
```

`x_cp` enters as a number (or a Mach-indexed array), so `metrics/` does **not** import the
aerodynamics subpackage — the caller composes them. That keeps `metrics/` free of model
dependencies, matching how `metrics/flight.py` takes a `Trajectory` and nothing else.

Not wired into `simulations/flight.py`. Static margin is a diagnostic the user computes from a
geometry plus a motor; it does not enter any run's state vector.

---

## 10. Feeding the existing adapters

`tables.py` is pure packaging — no physics. This is the whole of option C's integration.

### 10.1 `TabulatedAero` — the drag curve

```python
def build_tabulated_aero_config(
    geometry: VehicleGeometry, flow: FlowReference, *,
    mach: np.ndarray, burning: bool = False,
) -> TabulatedAeroConfig:
    """C_X0(Ma) from the build-up, packaged as the Mach-only table TabulatedAero already reads."""
```

Returns `TabulatedAeroConfig(mach=[...], cx=[...], cz=None)`. Mach must be sorted ascending
(`np.interp`'s unchecked requirement — `tabulated.py`'s own docstring says so); `tables.py`
validates it rather than letting a wrong table pass silently.

This closes `TabulatedAero`'s "(b) blocked on data" status from `aerodynamics.tex`:167 —
the data source is now a computation, not a CFD run.

Recommended default Mach grid for the builders: `0.05 … 1.30` step `0.01`, extended to `3.00` step
`0.05` when the shape's Stoney table supports it. Not hardcoded in `tables.py` — a module constant
`DEFAULT_MACH_GRID` the caller may replace.

### 10.2 `LinearizedAero` — the two scalars

```python
def build_linearized_aero_config(
    geometry: VehicleGeometry, flow: FlowReference, *,
    reference_mach: float, burning: bool = False,
) -> LinearizedAeroConfig:
    """(c_x0, c_z_alpha) evaluated at one reference Mach — literally aerodynamics.tex's own
    'linearized about x_0 = (Ma_0, 0, 0)' definition, with the numbers now computed instead of
    hand-entered."""
```

This is a strict improvement over today's hand-entered `c_x0 = 0.3` in `demo_rocket.toml`, and it
needs no change to `linearized.py`.

### 10.3 Stability diagnostics

```python
def build_stability_diagnostics(
    geometry: VehicleGeometry, *, mach: np.ndarray,
) -> StabilityDiagnostics:   # mach, c_z_alpha(Ma), x_cp(Ma), reference_diameter
```

`x_cp` has no adapter to flow into (no config field carries it), so it is returned for the caller to
pair with §9's `x_m(t)`. That is the honest shape: `x_cp` is a diagnostic today and this stage does
not pretend otherwise.

### 10.4 What is NOT changed

`models/protocols.py`, `models/aerodynamics/{linearized,tabulated,barrowman}.py` and
`simulations/flight.py` are **untouched by this stage, with no exception**. `config/selection.py`
and `models/registry.py` are untouched by every ticket **except RP-033**. Any other diff editing one
of these files is out of spec.

Why RP-033 exists at all (**D2, resolved as option B**): as written, option C's deliverable could
not be selected from a TOML scenario. `ModelSelection.params` is typed
`dict[str, float | int | str | bool]`, which cannot hold the `list[float]` fields
`TabulatedAeroConfig` requires; and `models/registry.py` registers only the `constant` atmosphere,
which returns `speed_of_sound = None`, so `_aero_drag_from_models` would feed `NaN` Mach into the
table. RP-033 makes both additive fixes and adds the end-to-end test that proves the chain works.
`simulations/flight.py` stays untouched even there.

---

## 11. LaTeX changes required

The paper is the spec of record; `tools/check_model_docs.py` enforces both directions. Nothing in
this stage may land without the matching LaTeX edit, and the LaTeX edit must land **last** (the
labels have to match what the code actually carries).

### 11.1 `dev/docs/latex/models/aerodynamics.tex`

**New `\paragraph`** under `\subsubsection{Coefficients}` (`model:aerodynamics:coeffs`), inserted
**after** `model:aerodynamics:coefficients` (the Barrowman paragraph, line 142) and **before**
`model:aerodynamics:cfd` (line 165):

```
\paragraph{Coefficients from the component build-up}
\label{model:aerodynamics:buildup}
```

Content: the drag build-up as a **third coefficient source**, peer of "Linearized" and "from body
geometry" — §7 of this document, in the paper's own derivation voice. Equations to carry, each with
its own label (all eight get an `Implements:` line in the owning module, §5.2):

| Label | Equation | Thesis |
|---|---|---|
| `eq:aero:cx0-buildup` | `C_{X_0} = C_fric + C_nose + C_trans + C_base + C_fin,press + C_parasitic` | (3.97) |
| `eq:aero:skin-friction` | the `C_f` regime set + compressibility corrections + the `S_ref` conversion | (3.78)–(3.85) |
| `eq:aero:stagnation-cd` | `q_stag/q` and `C_D,stag = 0.85 q_stag/q` | (B.1)/(B.2) |
| `eq:aero:nose-pressure` | the joint term, the sub-transonic power law, the conical closed form, and the `C_0 (C_3/C_0)^{log_4(f_N+1)}` data route | (3.86)/(3.87)/(B.3)–(B.9) |
| `eq:aero:transition-shoulder` | nose-cone machinery referenced to `π/4 (d_b² − d_f²)`, plus the supersonic-validity caveat | §3.4.3 prose |
| `eq:aero:transition-boattail` | the `γ`-piecewise factor × `C_D,base` × annulus ratio | (3.88) |
| `eq:aero:base-drag` | `0.12 + 0.13 Ma²` / `0.25/Ma`, and the motor-area subtraction | (3.94) |
| `eq:aero:fin-pressure` | leading edge (both profiles), `cos²Γ_L`, trailing edge, the `N t s` reference area | (3.89)–(3.93) |
| `eq:aero:parasitic` | `max{1.3 − 0.3 l/d, 1} C_D,stag` and its reference area | (3.95)/(3.96) |

**Extend** `model:aerodynamics:coefficients` (the Barrowman paragraph) rather than replacing it —
it is **re-framed as the cheap analytic tier**, honestly, since §3 of the proposal shows it is this
same method's small-angle, incompressible, no-transition limit. Add:

| Label | Equation | Thesis |
|---|---|---|
| `eq:aero:cna-component` | `C_{Nα,i} = 2[A(l) − A(0)]/A_ref`, with the signed transition case spelled out | (3.19) |
| `eq:aero:cp-component` | `X_B = (l A(l) − V)/(A(l) − A(0))` | (3.28) |
| `eq:aero:cna-sum` | the slope-weighted mean of the existing unlabelled equation at lines 150–157 | (3.29) |
| `eq:aero:fin-cna` | (3.40) with `β`, × `N/2` (3.53), × the interference table (3.54), × `K_T(B)` (3.56) | (3.40)/(3.53)/(3.54)/(3.56) |
| `eq:aero:fin-cp` | the trapezoidal MAC form | (3.34) |

**Add a label to the existing static-margin equation** (lines 64–71, currently unlabelled):
`\label{eq:aero:static-margin}` → implemented by `metrics/stability.py`.

**Stale `\notsim` markers to correct** — all four verified stale in `openrocket-aero-proposal.md`
§7 against this worktree:

| Line | Current claim | Correct status after this stage |
|---|---|---|
| 4 (subsection) | "nothing in this section is coded" | drag is wired into M1 through `_aero_drag_from_models`; rewrite to name what *is* coded and what is not (moments, damping, AoA terms) |
| 117 (`linearized`) | "derived here, not coded" | `models/aerodynamics/linearized.py` is the adapter every default run exercises — marker removed |
| 144 (`coefficients`) | "derived here in full, not coded" | `barrowman.py` exists, and this stage replaces its two approximations with (3.28)/(3.34)/(3.40) — marker removed, with the AoA extensions explicitly listed as still `\notsim` |
| 167 (`cfd`) | "neither coded nor derived, blocked on data" | `TabulatedAero` exists and the data is now *computed* by the build-up — rewrite: the scaffold is coded, a CFD/wind-tunnel source remains future work |

**Nomenclature additions** (`aerodynamics.tex`'s own `\nomenclature` block, lines ~255–300):
`\mathit{Re}` is already declared in `atmosphere.tex` — do **not** redeclare it. New entries:
`β`, `f_B`, `f_N`, `Γ_c`, `Γ_L`, `R_s`, `A_wet`, `C_fric`, `C_D,stag`, `C_3`, `γ` (boattail
length-to-height ratio — **check for a collision with the specific heat ratio** before using the
symbol; if `γ` is taken, rename to `f_{\text{bt}}` in both paper and code).

**One existing nomenclature entry becomes wrong and must be edited:** the `x_{\text{cp}}` entry says
it "is a fixed reference length under the linearized and geometric sources of coefficients, not a
time history". With `β` in (3.40), `x_cp` is a function of Mach. Reword to "a function of Mach under
the build-up source".

### 11.2 `dev/docs/latex/models/mass.tex`

- **Add `\label{eq:mass:cm}`** to the `x_m(t)` equation (lines 46–48, currently unlabelled) →
  implemented by `models/mass/centre_of_mass.py`. This closes the model-coverage audit's one
  unmarked uncoded item.
- **Add one sentence** to `model:mass:cm` recording the implemented restriction: the simulator
  carries `x_p` **constant**, so of the two sources of time-dependence the section names, only the
  depleting mass is coded; a moving `x_p(t)` stays derived-not-coded.
- `model:mass:total`'s existing `\notsim` ("coded, but collapsed… folding the casing into dry
  mass") is **still accurate** and is what §9.2's `m_s = Rocket.dry_mass` relies on — leave it,
  and cite it from the new sentence so the two stay consistent.

### 11.3 `dev/docs/latex/models/atmosphere.tex`

- **Resolve the `\restodo`** at lines 213–214 ("Settle whether any planned coefficient model is
  Reynolds-dependent"). The answer is now **yes**: §model:aerodynamics:buildup's skin-friction term
  consumes `Re`. Replace the `\restodo` and the "reserved name with no consumer" paragraph with a
  forward reference to the new paragraph, and state the **fixed-reference-altitude** restriction
  explicitly (one `Re` per table, §13's debt) — the paper must not imply a live `Re`.
- **Add `\label{eq:atmosphere:viscosity}`** to the Sutherland equation (currently unlabelled) →
  implemented by `models/atmosphere/viscosity.py`.
- **Remove the `\notsim`** at §model:atmosphere:viscosity ("derived here, not coded, and with no
  consumer anywhere in the report either") — both halves stop being true.

### 11.4 Backlog sections

`sec:backlog:aero-tables` is cited by `model:aerodynamics:cfd`'s `\notsim`. Its text should gain the
distinction this stage creates: a *computed* Mach table exists; the open item is a measured/CFD
table and the table's dimensionality in incidence. Likewise, add the §13 debt items (live `Re`, the
fin-CP Mach shift, AoA terms) where the aerodynamics backlog lives, so they are recorded in the
paper and not only here.

### 11.5 `Implements:` labels and the doc checker — mechanics the developer must get right

`tools/check_model_docs.py` runs three assertions (`tests/test_model_docs.py`, blocking, no marker):

1. every `Implements: eq:...` in `src/` resolves to a real `\label{}` — so **the LaTeX ticket must
   land before or with** the code that cites a new label, never after;
2. every `eq:*` label **not** marked `\simtodo`/`\notsim` has at least one `Implements:` reference —
   so adding a labelled equation without implementing it fails the suite. Every label in §11.1–11.3
   above is either implemented in this stage or must carry a marker;
3. every direct child directory of `models/` has a matching `models/<family>.tex`. **Verified:
   `model_family_dirs_in_src` uses `iterdir()`, so the nested `models/aerodynamics/openrocket/`
   package needs no new `.tex` file.** Likewise `models/atmosphere/viscosity.py` is a module in an
   existing family, not a new one.

**Marker spans are positional.** A label's span runs from its own `\label{}` to the *next*
`\label{}` of any kind in the same file. So `\notsim{}` exempts a label only when it appears
**after** that label and before the next one. The existing paragraph-level `\notsim` lines sit
*before* their `\label{model:...}` lines, which is harmless today only because `aerodynamics.tex`
has no `eq:` labels at all. Once §11.1's labels exist, any equation intended to stay unimplemented
needs its marker placed inside its own span.

---

## 12. Test and fixture plan

Four test classes, each proving something different. Keeping them apart matters because only the
first two are genuinely independent oracles.

### 12.1 Class A — analytic per-term tests (the real correctness evidence)

Hand-evaluable closed forms at specific Mach numbers, tolerance `ANALYTIC`. Examples:
`base_cd_component(0.5) == 0.12 + 0.13·0.25 == 0.1525`; `base_cd_component(2.0) == 0.125`;
`stagnation_cd(0.0) == 0.85`; `fin_le_rounded(1.0) == 1.214 − 0.502 + 0.1095`;
`boattail_factor(γ=2) == 0.5`, `(γ=3.5) == 0.0`; `C_f(Re=5e3) == 1.48e-2`;
`shapes.enclosed_volume("conical", ...) == π r² l / 3`;
`shapes.wetted_area("conical", ...) == π r sqrt(r² + l²)`;
`CentreOfMass.station(0) == cg_dry`-weighted value from the two-point lever arm.
**Every module in §5.2 needs its own class-A tests; this is where the port is actually verified.**

Branch-boundary tests are mandatory, since the method is piecewise: `Ma = 0.9`, `1.0`, `1.3`, the
`R_crit` crossing, `γ = 1` and `γ = 3`, each table's first and last Mach point.

### 12.2 Class B — schema and property tests

`VehicleGeometry` validation rules (§4.3) each with a rejecting case; derived properties (§4.2) each
against a hand-computed value; and — per D1 — `Rocket`'s reference cross-check validator: one
accepting case plus one rejecting case **per field** (`reference_diameter`, `reference_area`,
`length`), each asserting the error message names the field and both values. Plus
`demo_rocket.toml`'s migration:

```toml
[rocket]
dry_mass = 5.0
reference_area = 0.02              # unchanged — the only field any code path reads
reference_diameter = 0.15957691    # was 0.05; corrected to sqrt(4*0.02/pi), see §4.4
length = 1.2                       # unchanged — equals geometry.total_length
cg_dry = 0.6
inertia_dry = { roll = 0.01, pitch = 1.5, yaw = 1.5 }

[rocket.geometry.nose]
length = 0.3
base_diameter = 0.15957691
shape = "conical"

[rocket.geometry.forward_tube]
length = 0.9
diameter = 0.15957691

[rocket.geometry.fins]
count = 4
root_chord = 0.08
tip_chord = 0.04
semispan = 0.06
sweep_length = 0.03
thickness = 0.003
profile = "square"
station = 1.1

[rocket.aero]
name = "linearized"
params = { c_x0 = 0.3, c_z_alpha = 2.0 }

# [motor] (top-level table, unchanged except for D4's new field)
#   propellant_station = 0.7   # NEW, per §9.2 / §14 D4; cg_offset = 0.1 stays as it is
```

`geometry.total_length = 0.3 + 0.9 = 1.2` and `geometry.reference_area = π/4 · 0.15957691² = 0.02`
then satisfy the validator exactly, and **`reference_area` — the one value `src/` reads — does not
move, so no existing expected number changes.** §4.4 explains why the diameter, not the area, is the
field that gives.

### 12.3 Class C — the six MATLAB cross-check vehicles

**There are six geometries, not three.** The DRAG and LIFT scripts for the "same" vehicle describe
*different rockets*; a fixture that merges them would be wrong. Recorded here so no ticket assumes
one geometry serves both.

| Fixture | Source file | Geometry | `d_ref` |
|---|---|---|---|
| `v1d` | `DRAG/cd_mach_03_same.m` | haack(C=0) nose 0.30/0.08 → tube 1.3221/0.08. No transitions. | 0.08 |
| `v2d` | `DRAG/cd_mach_03_increase_D.m` *(filename is backwards — it models a **decrease**)* | nose 0.30/0.08 → tube 0.85/0.08 → boattail 0.10, 0.08→0.059 → tube 0.336/0.059 → boattail 0.0361, **0.0572**→0.0483 | 0.08 |
| `v3d` | `DRAG/cd_mach_03_decrease_D.m` *(backwards — it models a **flare**)* | nose 0.30/0.08 → tube 0.85/0.08 → shoulder 0.10, 0.08→0.103 → tube 0.336/0.103. No tail. | **0.103** |
| `v1l` | `LIFT/cles_calc_lift_sameD.m` | nose base 0.08, **no** mid transition, tail cone 0.0572→0.0483 | 0.08 |
| `v2l` | `LIFT/calc_lift_decreaseD.m` | 0.08→0.059 transition, tail 0.059→0.0483 | 0.08 |
| `v3l` | `LIFT/cles_calc_lift_increaseD.m` | 0.08→0.103 transition, tail 0.103→0.0754 | **0.103** |

Fins, all six: `N=3`, `c_r = c_t = 0.10`, `s = 0.08`, `sweep_length = 0.0577`, `t = 0.0025`,
`profile = "square"`. Rail buttons (DRAG files only): `count = 2`, `outer_diameter = 0.010`,
`inner_diameter = 0`, `length = 0.010` (a rail pin is modelled as a lug of length equal to its
diameter, per the thesis). Flow reference, all DRAG files: `h = 1300.5` m on the MATLAB's own ISA
expressions, `R_s = 20e-6`, `A_motor = 0` (coasting).

**Five facts about these fixtures that must be written into the fixture files, not discovered by a
failing test:**

1. **`v3d` is referenced to a different area than the MATLAB script.** Per Q6, `d_ref = 0.103`
   (max body diameter); the DRAG script used `SBT = π/4·0.08²`. Comparing our `C_D0` against the
   script's requires the factor `(0.08/0.103)² = 0.60307`. The fixture carries
   `reference_diameter_m` and the comparison applies the rescale explicitly — this is
   `openrocket-aero-proposal.md` §6.8's inconsistency, now resolved in our favour.
2. **`v2d`'s transition terms are both identically zero.** `γ = 0.10/0.021 = 4.76` and
   `γ = 0.0361/0.0089 = 4.06`, both `≥ 3`. A passing `v2d` transition comparison proves almost
   nothing; the shoulder/boattail logic is actually exercised by `v3d` and by class-A tests at
   `γ = 0.5/2/3.5`.
3. **`v2d` carries the D3 diameter step** (tube `0.059` into a tail cone whose fore diameter is
   `0.0572`). Under D3's recommended option our build-up charges a `base_step` term the MATLAB does
   not have; it is a separate named term in `DragBreakdown` precisely so the comparison stays
   term-by-term clean.
4. **The parasitic term differs by design**, not by error. The thesis's `max{1.3 − 0.3 l/d, 1}`
   multiplier is exactly `1` for a rail button (`l = d`), so only the reference area differs:
   `(3.96)` gives `2 · π/4 · 0.010² = 1.571e-4` m² against the MATLAB's `2·d·h = 1.600e-4` m² — a
   1.8% delta on a term the thesis puts at 0–10% of total drag. Recorded as a `known_deltas` entry.
5. **The lift fixtures have no stations**, so `x_cp` has **no MATLAB oracle at all** — only
   `C_{Zα}` and its per-component split are comparable. `x_cp` is covered by class-A tests of
   (3.28)/(3.34) and by the class-D equivalence test against `barrowman.py`.

Honest framing of what class C proves on the lift side: our (3.40) at `β = 1` *is* the LIFT
scripts' closed form, so the lift comparison is an **equivalence test** (it catches reference-area,
sign and factor errors — e.g. that `v3l`'s nose slope is `2(0.08/0.103)² = 1.2061`, not `2`), not an
independent validation. The drag side is a genuine transcription cross-check, limited by the fact
that the MATLAB's OpenRocket blocks are themselves LLM-generated (§6.9 of the proposal) — which is
why class A, not class C, carries the correctness burden.

*Indicative anchor, to be re-derived inside the test and not trusted as a golden:* evaluating the
`v3l` expressions by hand gives `C_{Zα} ≈ 5.26` per radian (`1.206 + 0.794 − 0.929 + 4.188`). A
result off by a factor near 2 or 1.66 points at the reference-area bug this fixture exists to catch.

### 12.4 Class D — equivalence and self-consistency tests

- **`normal_force_coefficients` at `Ma → 0` on a nose+fins-only geometry reproduces
  `barrowman_coefficients`** to `CROSSCHECK_OPENROCKET`, with the nose CP forced to the cone case.
  This links the new module to the tested old helper and is the cheapest regression net available.
- **`DragBreakdown.total` equals the sum of its own terms** (guards a forgotten term in (3.97)).
- **Every term is non-negative** across the Mach grid, and `base_step == 0` on any geometry that
  passes §4.3's continuity rule.
- **`CentreOfMass.propellant_mass`'s time derivative equals `LinearBurnMass.flow_rate`** on a grid.
- **`static_margin` is dimensionless-in-calibers**: scaling every length by `k` leaves `SM`
  unchanged (a property test, `tests/properties/`).
- **`S_ref` independence**: scaling `d_ref` and recomputing must move every per-term coefficient by
  exactly the area ratio. This is the test that would have caught `openrocket-aero-proposal.md`
  §6.8's bug.

### 12.5 Fixture layout and the `.ork` swap (Q8)

```
tests/data/openrocket_aero/
  vehicles.toml                 # the six geometries + their flow references, as config-loadable data
  expected/v1d.json … v3l.json  # one oracle file per fixture
```

Each oracle file:

```json
{
  "vehicle": "v1d",
  "oracle": "matlab-openrocket-block",
  "oracle_notes": "DRAG/cd_mach_03_same.m, '%% ADDED BY CLAUDE' block only; 0.1-0.7 block discarded per Q5",
  "reference_diameter_m": 0.08,
  "flow": { "density_kg_m3": null, "speed_of_sound_m_s": null, "dynamic_viscosity_pa_s": null },
  "mach": [],
  "terms": { "friction": [], "nose_pressure": [], "transition_pressure": [], "base": [],
             "fin_pressure": [], "parasitic": [] },
  "total": [],
  "known_deltas": [ { "term": "parasitic", "rtol": 0.02, "reason": "(3.96) area vs MATLAB n*d*h" } ]
}
```

The three rules that make the Q8 swap a data change and nothing more:

1. **The test never hardcodes a number.** `d_ref`, the flow reference and the Mach grid all come
   from the oracle file; the test builds `FlowReference.explicit(**file["flow"])` so the oracle's
   own atmosphere is used, not ours. An `.ork` export carries its own atmosphere, and that is
   exactly the field it fills.
2. **Empty arrays mean "oracle not supplied yet".** The test `pytest.skip`s with a message naming
   the file and the `oracle` field, instead of failing or silently passing. The fixture structure,
   the loader and the comparison logic all land in this stage; the numbers land when the user
   produces them (from MATLAB now, from `.ork` later).
3. **`oracle` and `known_deltas` are data.** Switching `"oracle": "openrocket-ork"` and clearing
   `known_deltas` (an `.ork` export has no MATLAB deviations) needs **no code edit**. A future
   looser `.ork` tolerance gets its own `tests/tolerances.py` entry at that time; this stage adds
   only `CROSSCHECK_OPENROCKET` (`rtol = 1e-6`, for formula-equivalence and term-level transcription
   comparisons).

Markers: all four classes run in the **default** suite — they are pure, fast and deterministic.
Nothing here is `perf`, `crosscheck` (that marker means "against rocket-physics v1") or
`validation` (that marker means "real fx27 reference numbers"). A future `.ork` oracle is the first
legitimate user of a new marker, and it is not added now.

---

## 13. Non-functional decisions

| Topic | Decision |
|---|---|
| **Where the cost lives** | The build-up runs **once, at wiring time**, producing a table. Nothing in it lands on the integrator's hot path. This is option C's central benefit and the reason branch-heavy, table-driven code is acceptable here. |
| **Vectorisation** | Every function is vectorised over Mach (numpy), matching the project's array-in/array-out convention. No ensemble axis — geometry is per-vehicle, not per-ensemble-member. Dispersing geometry across an ensemble is a separate future stage. |
| **Quadrature** | `shapes.py` uses `scipy.integrate.quad` for wetted area / enclosed volume. Build-time only; accuracy over speed. A closed form is used where one exists (cone, frustum, cylinder) and the quadrature path is tested against it. |
| **Purity** | No I/O anywhere in `openrocket/`, `centre_of_mass.py` or `stability.py`. The Stoney tables are module-level `tuple` constants, not data files — `tools/layers.py`'s no-I/O rule, and it keeps provenance in the docstring beside the numbers. |
| **Errors** | `ModelError` (`errors.py`) for an atmosphere adapter that cannot supply temperature/speed of sound; pydantic `ValidationError` for geometry; never a silent `NaN`. |
| **Warnings** | The supersonic-shoulder caveat is a returned flag on `DragBreakdown`, not `warnings.warn` — the project has no warning convention and a returned value is testable. |

Recorded technical debt, in priority order (each to be written into the paper's backlog, §11.4):

1. **Live Reynolds number (option B).** The table bakes in one altitude. Costless today because
   `flight.py` fixes the atmosphere at `Site.elevation` anyway; becomes a real error the day an
   altitude-varying atmosphere tier is registered **or** the day the drag callable gains `h`. The
   promotion path is: `FlowState` gains `Re` (or altitude + an atmosphere handle) → the subpackage
   gains a registered `AeroModel` adapter → `C_X0` responds to altitude and a future airbrake.
2. **Fin CP Mach shift (3.35)/(3.36).** Excluded because its supersonic branch is only valid above
   `Ma = 2`, outside the validated range (§8).
3. **AoA terms** (§3.4.7 axial scaling, Galejs body lift, `sin α/α`, supersonic fin `C_{Nα}`) — M2,
   when there is an `α` to validate against.
4. **Moving propellant station `x_p(t)`** — needs a grain-geometry input the config does not have.
5. **Thrust-curve-coupled propellant depletion** in `CentreOfMass` — pairs with the existing
   thrust-depletion work, not with this stage.
6. **Two-table burning/coasting handling.** `C_X0(Ma, burning)` is served as two tables; a run that
   wants both must switch at burnout, which no current wiring does.

---

## 14. Decision points — ALL RESOLVED by the user (2026-12-09)

Four forks the design work surfaced; Q1–Q8 (§3) were already settled before it. **All four are now
answered and this document is the final spec.** One answer differed from the recommendation — D1 —
and §4.2, §4.4 and §12.2 are written to the user's choice, not to the recommendation.

| # | Resolution | Matches recommendation? | Blocks |
|---|---|---|---|
| D1 | **Option C** — keep the three fields mandatory and user-settable; add a validator cross-checking them against the geometry | **No** (recommendation was option A, remove → properties) | RP-017 |
| D2 | **Option B** — include the wiring wave now: list-valued `params`, `atmosphere.isa` registered, one end-to-end test | Yes | RP-033 is in scope |
| D3 | **Option A** — allow the step, charge an OpenRocket-faithful annulus `base_step` term | Yes | RP-017 validators, RP-025 |
| D4 | **Option C** — add an explicit `Motor.propellant_station` field | Yes | RP-029 |

### D1 — `reference_area` / `reference_diameter` / `length` on `Rocket` — RESOLVED: option C

**Purpose:** Q6 says `d_ref`/`S_ref` must be derived from geometry, not configured. How far does
that go in the config schema?

| Option | Pros | Cons | Cost |
|---|---|---|---|
| **A. Remove the three fields, add read-only properties** *(recommended, NOT chosen)* | Q6 satisfied literally; impossible to configure a wrong reference area; one obvious source of truth | breaking: every scenario TOML that sets the three fields fails to load (strict `extra="forbid"`) | ~1 ticket |
| **B. Keep the fields optional, derive when absent, validate when present** | non-breaking; an override escape hatch | two sources of truth for the same number | ~1.3 tickets |
| **C. Keep the fields mandatory, cross-check against geometry in a validator** — **CHOSEN** | smallest diff; no TOML schema breakage; the declaration is still *checked*, so the §6.8 bug class is caught at load rather than silently simulated | the user still hand-enters a number the geometry already implies; and both existing fixtures turn out to be internally inconsistent, so they must be corrected anyway (§4.4) | ~0.8 ticket, folded into RP-017 |

**As implemented (§4.4):** the three fields stay; one `model_validator` on `Rocket` compares each
against `geometry.reference_diameter` / `geometry.reference_area` / `geometry.total_length` within
`REFERENCE_CONSISTENCY_RTOL = 1e-6` and raises `ValidationError` naming the field and both values.
The geometry remains the authority for every computation (§4.2) — no model reads the config field.

**One consequence the choice carries, discovered while writing the validator spec and flagged
rather than absorbed:** `demo_rocket.toml` declares `reference_area = 0.02` with
`reference_diameter = 0.05` (true area `1.9635e-3` — a factor of 10.2), and
`test_rocket.py`'s inline dict is off by 13%. The validator rejects both, so "no TOML breakage" does
not hold for the repository's own fixtures. §4.4 specifies the fix — move `reference_diameter` to
`0.15957691`, keep `reference_area = 0.02` — chosen because `reference_area` is the only one of the
three that any code path reads, so no existing expected number moves. The alternative (keep
`d = 0.05`, set `area = 1.9635e-3`) changes demo-scenario drag by 10.2× and is available on request.
**No new decision is required to proceed**; this note exists so the user is not surprised by a
fixture diff.

### D2 — how the computed table reaches an actual simulation run — RESOLVED: option B (as recommended)

**Purpose:** option C's deliverable is a library-level `TabulatedAeroConfig`. Nothing can currently
select it from a scenario file (§10.4): `ModelSelection.params` cannot hold `list[float]`, and only
the `constant` atmosphere is registered, which returns `speed_of_sound = None` → `NaN` Mach.

| Option | Pros | Cons | Cost |
|---|---|---|---|
| **A. Out of scope for this stage** | honours "registry untouched" literally; smallest spec; the build-up is still fully tested and usable from Python | the headline benefit (Mach-dependent drag in a real run) is not demonstrable end-to-end; no integration test exists | 0 tickets |
| **B. One small wiring wave** (recommended): widen `ModelSelection.params` to `float|int|str|bool|list[float]` (still JSON/TOML-safe, so §5.1's rule holds) + register `IsaTroposphere` as `atmosphere.isa` + one end-to-end scenario test | a TOML scenario can run real Mach-dependent drag; proves the whole chain; both edits are additive and tiny | touches `config/selection.py`, `models/registry.py` and `test_registry.py`'s exact-count assertion — i.e. steps outside the "untouched" promise | 2 small tickets (RP-033/RP-034) |
| **C. Full option B architecture** (live adapter, `FlowState` carries `Re`) | the real end state; airbrake-ready | a seam change on the hot path; explicitly deferred by Q3 | a later stage |

**Recommendation: B, as a clearly-fenced final wave the user can decline.** Without it this stage
ships a correct computation that no scenario can use; with it, `demo_rocket.toml` can be switched
from `c_x0 = 0.3` to a computed curve and the difference is visible in a trajectory.

### D3 — a mid-body diameter step that is not a modelled transition — RESOLVED: option A (as recommended)

**Purpose:** the MATLAB `v2d` vehicle has a tube of `0.059` m feeding a tail cone whose fore
diameter is `0.0572` m. OpenRocket's own `calculateBaseDrag` charges base drag over that annulus;
the MATLAB ignores it. What does our schema do?

| Option | Pros | Cons | Cost |
|---|---|---|---|
| **A. Allow the step, charge an OpenRocket-faithful annulus base-drag term, expose it as a separate `base_step` field** (recommended) | faithful to the real source; the fixture stays loadable as-written; the delta vs MATLAB is isolated in one named term, so the cross-check stays clean term-by-term; zero on any clean vehicle | one more term to implement and test (~small); a user can express a sloppy geometry and get a quietly-larger drag | +0.3 ticket |
| **B. Reject the step in validation** | forces clean geometry; fewer terms | the `v2d` fixture cannot be expressed as the script writes it — we would have to "correct" the oracle's geometry to `0.059`, changing the oracle; and it diverges from what OpenRocket actually does | −0.3 ticket |
| **C. Allow the step and ignore it** (the MATLAB's behaviour) | matches MATLAB exactly | silently loses real drag; a geometry bug becomes invisible | −0.3 ticket |

**Recommendation: A.** The deciding argument is Q8: when the `.ork` oracle arrives it *will* include
this annulus, because OpenRocket computes it. Option B or C would have to be undone at that point.

### D4 — the propellant station `x_p` for `x_m(t)` — RESOLVED: option C (as recommended)

**Purpose:** §9.2 needs the propellant centroid station. `config/motor.py` has
`cg_offset: float` with **no documented meaning** (no docstring, no consumer in `src/`).

| Option | Pros | Cons | Cost |
|---|---|---|---|
| **A. Define `Motor.cg_offset` as "the propellant centroid station, measured aft of the nose tip"** | no schema change; the field finally gets a consumer and a definition | if the user meant something else (offset from the dry CG, or from the motor's own forward end), every static margin is wrong by that amount — a silent error | 0 extra |
| **B. Define it as "offset of the propellant centroid from `Rocket.cg_dry`", i.e. `x_p = cg_dry + cg_offset`** | reads naturally as an "offset"; `demo_rocket.toml`'s `cg_offset = 0.1` with `cg_dry = 0.6` then puts propellant at 0.7 m of a 1.2 m rocket, which is physically sensible | still an interpretation of an undocumented field | 0 extra |
| **C. Add an explicit `propellant_station: float` to `Motor`** (recommended) and leave `cg_offset` alone until its own owner defines it | unambiguous, self-documenting, same axis as every other station in the project; no guess is embedded in a stability number | one more config field; `demo_rocket.toml` and `test_motor.py` edited | +0.2 ticket |

**Recommendation: C**, unless the user can state what `cg_offset` means — in which case B (or A)
becomes free. **This is a question only the user can answer**, and a wrong answer silently biases
every static margin, so it must not be guessed.

---

## 15. Rejected options

Recorded so they are not re-proposed. Option A (replace `barrowman.py`) and option B (a live
registered adapter) are argued in full in `openrocket-aero-proposal.md` §9 and not repeated.

| Rejected | Why |
|---|---|
| **A full OpenRocket-style component tree** (recursive stages, pods, arbitrary ordering) | Q7. Every known vehicle fits the fixed five-slot structure; a tree costs a traversal API, ordering rules, per-component warning plumbing and a much larger validation surface, for zero present benefit. The fixed structure is a one-way door only in the sense that growing it later is additive (a new optional slot), not a rewrite. |
| **Removing `Rocket.reference_area`/`reference_diameter`/`length` in favour of derived properties** | D1 option A, recommended but **not** chosen: the user kept the fields and took the cross-check validator (D1 option C) to avoid a TOML schema break. The geometry stays the computational authority either way (§4.2). |
| **`Rocket.reference_*` fields as *optional* with derive-when-absent** | D1 option B. Two sources of truth, and a "validate when present" rule that is strictly more complex than validating always. |
| **A 2-D `(Ma, burning)` drag table** | `TabulatedAero` interpolates over Mach only; interpolating across a boolean would be silently wrong. Two explicit tables instead (§7.6). |
| **`dynamic_viscosity` as a new `AtmosphereState` field** | It is a pure function of `ambient_temperature`, which the state already carries. A new field would touch `protocols.py` for no freedom gained and would make every adapter decide whether to fill it (§6.1). |
| **A transonic blend of the skin-friction compressibility correction** | The thesis switches at `Ma = 1`; the blend is the MATLAB author's own addition (§6.5 of the proposal). Numerically smoother, but not the method. Kink at `Ma = 1` kept, deliberately (§7.2). |
| **Porting the MATLAB's 0.82 ogive factor to non-ogive noses** | (B.8) applies to ogives only; the modelled nose is Haack/Von Kármán, which takes the (B.9) data route (§7.3, proposal §6.4). |
| **A `Transition.kind: Literal["shoulder","boattail"]` field** | Derivable from the two diameters, and a declared kind could contradict them (§4.1). |
| **A `CentreOfMassModel` protocol + registry entry** | Static margin is a diagnostic; M1's RHS has no moment equation. The D3 precedent (an analytic source is a pure un-registered helper) applies directly (§9.1). |
| **Keeping the MATLAB's 0.1–0.7 block as a selectable second source** | Q5. Two different methods stitched at `Ma = 0.7` with a discontinuity the scripts themselves print. |
| **Adding fin–body interference drag** (`CDINT`) | Excluded by the method itself; the MATLAB adds it back (proposal §6.1). |

---

## 16. Cached source facts

Everything needed to implement this stage **without re-opening `techdoc.pdf`, the MATLAB files, or
OpenRocket's Java source**. Cached deliberately so later rounds and the implementing developer do
not repeat the research.

**Where the method itself lives (already extracted — read these, not the PDF):**

| Need | Read |
|---|---|
| every drag equation, in full, with page/equation citations | `openrocket-aero-proposal.md` §2 (and §4 for transitions) |
| every lift equation and the six extensions | `openrocket-aero-proposal.md` §3 |
| MATLAB↔thesis line-by-line mapping (what traces, what does not) | `openrocket-aero-proposal.md` §5, §6 |
| the thesis's own page/equation index | `openrocket-aero-proposal.md` appendix |
| the nine Stoney `C_3` tables, verbatim, plus the shape→table switch, `calculateStagnationCD`, `calculateBaseDrag` | `stoney-c3-research-notes.md` §1 and §2 |

**Facts verified in *this* worktree during this spec's writing (do not re-verify):**

- `Rocket.reference_area` has exactly one reader in `src/`: `simulations/flight.py:277`.
  `reference_diameter`, `length`, `cg_dry`, `inertia_dry`, `geometry` have **no reader in `src/` at
  all** — which is why §4.4 lets the diameter, not the area, absorb the fixture correction.
- Fixture inconsistency, measured: `demo_rocket.toml` `area 0.02` vs `diameter 0.05`
  (`π/4 d² = 1.9635e-3`, 10.2×); `test_rocket.py` inline dict `area 0.02` vs `diameter 0.15`
  (`1.7671e-2`, 13%). `sqrt(4·0.02/π) = 0.15957691`.
- `demo_rocket.toml` is used by `tests/unit/config/test_scenario.py`,
  `tests/unit/models/test_aerodynamics_barrowman.py`, `tests/unit/simulations/test_flight.py` and
  `tests/unit/test_api.py` — the four modules a change to its `reference_area` would ripple into.
- The `drag_force` unit tests (`tests/unit/dynamics/test_forces.py`) and the
  `_aero_drag_from_models` tests pass `reference_area=0.02` **directly**, not via a scenario, so
  they are unaffected by any fixture choice.
- `barrowman_coefficients` has **no caller in `src/`** — only `tests/unit/models/test_aerodynamics_barrowman.py`.
- `AtmosphereState` already carries `ambient_temperature` and `speed_of_sound` (both optional);
  `IsaTroposphere` fills both, `ConstantAtmosphere` fills neither.
- `register_builtin_adapters` registers **exactly seven** adapters — `atmosphere.constant`,
  `wind.zero`, `thrust.constant`, `gravity_magnitude.constant`, `gravity_direction.flat-earth`,
  `aerodynamics.linearized`, `aerodynamics.tabulated` — and `atmosphere.isa` is **not** among them.
  `test_registry.py::test_register_builtin_adapters_populates_exactly_the_seven_builtin_ones`
  asserts the exact set *and names the count in its own function name*, so D2 option B must rename
  that test as well as update it.
- `_aero_drag_from_models` sets `mach = NaN` when `speed_of_sound is None`, by design, "so it fails
  loudly the day an adapter that does read `mach` is wired in here". That day is D2 option B.
- `ModelSelection.params` is `dict[str, float | int | str | bool]` — no `list`. `ThrustCurveSpec`
  is the project's precedent for list-valued config: a dedicated nested `ConfigModel` with explicit
  `list[float]` fields, *not* a widened `params`. (D2 option B widens `params` anyway, as the
  smaller diff; an `AeroTableSpec` following the `ThrustCurveSpec` pattern is the alternative and
  is noted here so the developer does not have to find the precedent.)
- `tools/check_model_docs.py::model_family_dirs_in_src` uses `iterdir()` — nested packages under a
  family need no `.tex`. Marker spans are label-to-next-label, positional.
- `aerodynamics.tex` has **zero** `\label{eq:...}`; `mass.tex`'s `x_m(t)` equation and
  `atmosphere.tex`'s Sutherland equation are both unlabelled. The static-margin equation
  (`aerodynamics.tex` lines 64–71) is unlabelled.
- `atmosphere.tex`'s Sutherland form (`μ_ref = 1.716e-5`, `T_ref = 273.15`, `S = 110.4`) collapses
  to the MATLAB's `1.4581e-6 · T^{3/2}/(T + 110.4)` — the same law, agreeing to ~7e-5 relative.
- `tests/tolerances.py` currently defines `ANALYTIC`, `REGRESSION`, `CROSSCHECK_V1`,
  `VALIDATION_FX27`, `PERF`, `RK4_EVENT_TIME`, `FLOAT_EPSILON`. The `crosscheck` pytest marker
  means "against rocket-physics v1"; `validation` means "real fx27 numbers". Neither fits this
  stage's tests, which run by default.

**Library-documentation lookups:** none were needed. Nothing in this stage is version-specific
beyond `pydantic` v2 and `scipy.integrate.quad`, both already used in the codebase
(`config/_base.py`, `numerics/scipy_ivp.py`). No Context7 query was required, and none should be
needed during implementation.
