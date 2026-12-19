## Кратко (RU)

Вердикт: **PASS, блокеров нет.** Независимая проверка схемы `VehicleGeometry` (§4.1), всех
производных свойств (§4.2) и всех 7 правил валидации (§4.3) — вручную построенными геометриями
(не фикстурами разработчика), включая асимметрию правила 2 (rearward step легален только у
`tail_transition`, forward step запрещён всюду, `mid_transition` требует точного совпадения в обе
стороны). Перекрёстная проверка `Rocket` (reference_area/reference_diameter/length vs geometry)
проверена отдельно построенными accept/reject-кейсами на каждое поле; сообщения об ошибках
однозначно называют поле и оба значения (объявленное и выведенное) — ошибка `reference_area` не
читается как ошибка `reference_diameter`. Инвариант `demo_rocket.toml`: `reference_area` осталось
бит-в-бит `0.02`, `test_flight.py`/`test_api.py` не менялись (diff против `origin/main` пустой).
Полный прогон: **423/423 passed**, `ruff check` чисто, `ruff format --check` чисто,
`test_model_docs.py` (блокирующий LaTeX↔код чек) — 20/20 passed. `mypy` — 1 pre-existing ошибка в
`barrowman.py:96`, не связана с этим тикетом (существует и на `origin/main`, advisory, не в гейте).
Находки — только nitpick-уровня (2 шт.), ни одна не блокирует RP-018+.

---

## QA report: RP-017 (VehicleGeometry schema + Rocket cross-check)

Scope checked: `src/rocket_physics/config/geometry.py`, `src/rocket_physics/config/rocket.py`,
`tests/data/demo_rocket.toml`, `tests/unit/config/test_rocket.py`,
`tests/unit/config/test_geometry.py`, one-line docstring fix in
`src/rocket_physics/models/aerodynamics/barrowman.py`, against
`dev/docs/architecture-openrocket-aero.md` §4 (lines 136-368) and §12.2 (lines 1056-1104).

### 1. Schema fidelity to §4.1

Field-by-field comparison of `NoseCone`/`BodyTube`/`Transition`/`FinSet`/`LaunchLug`/
`VehicleGeometry` against the spec: names, types, `gt`/`ge` constraints, defaults and field order
all match exactly, including the three deliberate items called out in the ticket:

- No `Transition.kind` field (shoulder/boattail stays derived from `aft_diameter` vs
  `fore_diameter`).
- `joint_angle_deg` defaults to `0.0`.
- `surface_roughness_m` defaults to `20e-6` (own test: `test_surface_roughness_m_defaults_...`,
  independently confirmed by `model_validate`).

No discrepancy found. **PASS.**

### 2. Derived properties (§4.2) — independent hand computation

Built two geometries from scratch (none of the numbers are reused from the developer's own
fixtures A/B in `tests/unit/config/test_geometry.py`):

- Mandatory-slots-only geometry (nose+forward_tube+fins, `haack` nose shape, independently chosen
  dimensions).
- Full-stack geometry with every optional slot populated (`mid_transition`, `aft_tube`,
  `tail_transition`, `launch_lug`), including a tie case where `mid_transition.aft_diameter`
  equals `aft_tube.diameter` (both `0.3`, to probe `max_diameter_component`'s tie-break).

For both, computed by hand in a standalone script (not importing any helper from `geometry.py`)
and compared against the live properties: `max_body_diameter`, `reference_diameter`,
`reference_area`, `total_length`, `fineness_ratio`, `nose_fineness_ratio`, `base_diameter`,
`wetted_area_body` (cone + tube + two frustums), `wetted_area_fins`, `fin_frontal_area`,
`fin_root_radius` (via `body_radius_at`), `leading_edge_sweep_angle`, `midchord_sweep_angle`,
`fin_area`, `mean_aerodynamic_chord`. All matched to floating-point tolerance (`math.isclose`),
zero mismatches. **PASS.**

Observation (nitpick, not a defect): `max_diameter_component`'s tie-break order (first candidate
in insertion order wins a tie) is unspecified by §4.2/§4.4 and undocumented in `rp017-notes.md`.
It only affects the wording of a diagnostic error message, never a computed value — no functional
impact. See Finding N1.

### 3. Validation rules (§4.3), rules 1-7 — independent rejecting/accepting cases

Constructed fresh test cases (own numbers, not the developer's fixtures) for every rule:

- **Rule 1** (`nose.base_diameter == forward_tube.diameter`): confirmed reject on mismatch via
  `ConfigError`/`ValidationError`, not an unrelated pydantic type error.
- **Rule 2 asymmetry** (the task's specific stress target) — built a 5-component stack
  (`nose/forward_tube/mid_transition/aft_tube`, `aft_tube.diameter=0.12`) and tried `tail_transition`
  with:
  - `fore=0.08` (rearward step) → **accepted**, as required.
  - `fore=0.12` (exact match, no step) → **accepted**.
  - `fore=0.2` (forward-facing step) → **rejected**, as required.
  - `fore=0.08` rearward step but with `aft_diameter=0.3` (the transition's *own* internal shoulder
    widening after a legal rearward entry step) → **accepted** — confirmed rule 2 only gates the
    entry step, not the transition's own shoulder/boattail shape, matching §4.3 rule 2's text.
  - `mid_transition`'s stricter continuity: `fore` exactly matching `forward_tube.diameter` and
    `aft_tube.diameter` exactly matching `mid_transition.aft_diameter` → accepted; `fore` off by
    `0.01` in *either* direction (both smaller and larger) → **rejected both ways**, and
    `aft_tube.diameter` off by `0.01` from `mid_transition.aft_diameter` → **rejected**. This
    confirms `mid_transition` has no rearward-step exemption, exactly per spec.
- **Rule 3** (slot coherence): `aft_tube` without `mid_transition` → rejected; `tail_transition`
  with only `forward_tube` present → accepted (own case, matches dev's own test but independently
  re-derived).
- **Rule 4** (fin station): a fresh mandatory-slots-only geometry with `station + root_chord`
  exceeding `total_length` by `0.03` → rejected with the exact expected message substring; moving
  the station back by `0.05` → accepted, derived properties recomputed and matched by hand (§2).
- **Rule 5** (reverse-taper fins legal, `count>=1` enforced): confirmed `tip_chord > root_chord`
  accepted; `count=0` rejected at the `FinSet` field level.
- **Rule 6** (`launch_lug.inner_diameter < outer_diameter`): confirmed reject on `>=`
  (both strictly-greater and exactly-equal cases checked by the developer's own tests; spot-checked
  the equal case independently — rejected, not an off-by-one acceptance).
- **Rule 7** (shape parameter `[0,1]` generic range): confirmed accept at `0.5`/`0.7` boundaries-ish
  values on both `NoseCone` and `Transition`, reject above `1.0` and below `0.0`.

All 7 rules fire for the right reason in every case tried (`ValidationError`/`ConfigError`, message
text names the mismatching fields, not a generic pydantic type-coercion error). **PASS.**

### 4. `Rocket` cross-check validator — independent accept/reject cases + message audit

Built a fresh `Rocket` + `VehicleGeometry` pair from scratch (own numbers, `D=0.1`,
`total_length=0.8`) — not reusing the developer's `_D_REF`/`_make_rocket()` fixtures in
`tests/unit/config/test_rocket.py`:

- Accepting case: declared `reference_area`/`reference_diameter`/`length` all consistent with
  `geometry` → validates.
- Rejecting case per field (`reference_diameter` 3x off, `reference_area` 0.5 vs true ~0.00785,
  `length` 5.0 vs true 0.8) → each raises `ValidationError` naming exactly one field.

Message audit (requirement 4a-c):
- `reference_diameter` error: `"reference_diameter=0.30000000000000004 does not match
  geometry.reference_diameter=0.1 (max diameter set by nose.base_diameter)"` — field named,
  both values present, unambiguous.
- `reference_area` error: `"reference_area=0.5 does not match geometry.reference_area=
  0.007853981633974483, which is pi/4 * reference_diameter**2 with reference_diameter set by
  nose.base_diameter (=0.1)"` — the word `reference_diameter` appears only inside an explanatory
  clause ("which is pi/4 * reference_diameter**2..."), the actual field-under-error
  (`reference_area=...does not match geometry.reference_area=...`) is the first clause and is
  unambiguous. Read this as a human: it cannot be misread as a `reference_diameter` mismatch
  report — confirms the code-review fix mentioned in the ticket actually landed correctly.
  **PASS.**
- `length` error: `"length=5.0 does not match geometry.total_length=0.8"` — unambiguous.

Also confirmed: when both `reference_diameter` and `reference_area` would independently mismatch,
only the first (`reference_diameter`) is reported (the validator short-circuits on `raise`) — this
is a reasonable implementation choice, not a defect, since each field already has its own
dedicated accept/reject test and the per-field tests never combine two simultaneous mismatches.

### 5. Fixture migration invariant

- `demo_rocket.toml`: independently recomputed `pi/4 * 0.15957691216057307**2` in a bare Python
  session → `0.02` **bit-for-bit** (difference is exactly `0.0`, not merely within tolerance).
  `reference_area = 0.02` and `length = 1.2` are textually unchanged in the diff against
  `origin/main` (`git diff origin/main -- tests/data/demo_rocket.toml` shows only the diameter
  value and the geometry block changing).
- `git diff origin/main -- tests/unit/simulations/test_flight.py tests/unit/test_api.py` is
  **empty** — confirmed byte-identical to `origin/main`, no numeric assertion moved in either file.
- Cross-checked `tests/unit/config/test_rocket.py`'s own `_D_REF = sqrt(4*0.02/pi) =
  0.15957691216057307` against the TOML fixture's value — identical to 17 significant digits,
  confirming the two independently-authored constants didn't drift apart.

**PASS**, invariant holds exactly as specified in §12.2.

### 6. Regression — independent run

Run from this worktree, not trusting the developer's report:

- `uv run pytest -q` → **423 passed**, 0 failed, 0 skipped, 0 errors.
- `uv run ruff check .` → "All checks passed!"
- `uv run ruff format --check .` → "140 files already formatted"
- `uv run pytest -q tests/test_model_docs.py` (blocking LaTeX↔code doc checker) → **20 passed**.
- `uv run mypy` (advisory, not gated per project profile) → 1 pre-existing error,
  `src\rocket_physics\models\aerodynamics\barrowman.py:96: error: Unsupported operand types for
  / ("float" and "None")`. Confirmed this is **not introduced by RP-017**: the only change RP-017
  made to that file is the one-line docstring fix (verified via
  `git diff origin/main -- src/rocket_physics/models/aerodynamics/barrowman.py`, which touches only
  comment/docstring lines, not line 96's logic). Not in scope for this ticket; flagged only for
  awareness, not as an RP-017 defect.
- `git diff origin/main --stat` confirms only the 11 files the ticket claims to touch changed —
  no scope creep into unrelated modules.

**PASS**, all gated checks green independently.

### 7. Anything silently skipped beyond `rp017-notes.md`'s disclosures

Checked the module docstring, `rp017-notes.md`, and the architecture doc's §4.4 blast-radius table
against the actual diff. One non-conformance found, but it is in the *spec's prediction*, not in
the code:

- §4.4's blast-radius table predicts that `tests/unit/config/test_scenario.py`,
  `test_dispersion.py`, `tests/unit/types/test_simulation_result.py` and
  `tests/unit/simulations/test_flight.py` would each need an inline `Rocket(...)` construction to
  gain a `geometry=` field. Grepping all four files for `Rocket(` / `geometry=` / inline
  construction found **none** — none of them construct a `Rocket` inline at all (they go through
  `demo_rocket.toml` or don't touch `Rocket` directly), so there was nothing to update, and the
  developer correctly touched zero of those four files. This is a stale/inaccurate prediction in
  the architecture doc written before RP-017 started, not a gap in the implementation — flagged as
  informational only (Finding N2).

No other silent skips or stubs found beyond what `rp017-notes.md` already discloses (cone-only
nose for all shapes, generic `[0,1]` shape-parameter range, `Transition.shape` stored-but-unconsumed,
minimal demo fixture). **PASS.**

---

## Findings

| ID | Severity | Area | Summary |
|----|----------|------|---------|
| N1 | nitpick | `geometry.py::max_diameter_component` | Tie-break order between candidates with equal diameter is implementation-defined (first in insertion order wins) and undocumented. Only affects wording of a diagnostic error message, never a computed value or a pass/fail outcome. No action required for RP-017; worth a one-line docstring note if it bothers a future reader. |
| N2 | nitpick | `architecture-openrocket-aero.md` §4.4 | The blast-radius table predicts `geometry=` additions to `test_scenario.py`/`test_dispersion.py`/`test_simulation_result.py`/`test_flight.py` that turned out to be unnecessary (none of those files construct `Rocket` inline). Not a code defect — the implementation correctly left them untouched — but the architecture doc's prediction didn't hold; informational for whoever next edits that doc. |

No blocker, major, or minor defects found.

## Test suite / lint summary (independent run, this worktree)

- `uv run pytest -q`: **423 passed**, 0 failed.
- `uv run pytest -q tests/test_model_docs.py`: **20 passed**, 0 failed (blocking doc checker).
- `uv run ruff check .`: clean.
- `uv run ruff format --check .`: clean.
- `uv run mypy`: 1 pre-existing error (unrelated to RP-017, advisory only).

## Verdict

**PASS.** No blockers or majors. RP-017's schema, derived properties, validation rules and the
`Rocket` cross-check validator all match `architecture-openrocket-aero.md` §4 exactly, verified by
independently-constructed test cases (not just re-running the developer's own suite). The fixture
migration invariant holds bit-for-bit. Full regression is green. Safe for RP-018+ to build on this
schema as their foundation.
