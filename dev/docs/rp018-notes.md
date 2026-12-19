## Кратко (RU)

Заметки для RP-022 (и далее) о том, что RP-018 построил и — важно — НЕ построил из-за реального
конфликта с архитектурой. Главное: `models/aerodynamics/openrocket/shapes.py` — чистый L1-модуль
с `radius_at`/`wetted_area`/`enclosed_volume`/`planform_area` для всех 6 форм носового конуса
(`conical`, `ogive`, `ellipsoid`, `power`, `parabolic`, `haack`), квадратура через
`scipy.integrate.quad`, замкнутая форма только для `conical` как регрессионная проверка (тест
сравнивает квадратуру с формулой конуса). **`config/geometry.py`'s `body_radius_at`/
`wetted_area_body` НЕ переключены на `shapes.py`** — это осознанное отклонение от текста тикета
RP-018, который предлагал "сделать диспетчеризацию", потому что архитектурный документ
(`architecture-openrocket-aero.md` §5.1, строки 405-409) явно требует: `config/geometry.py` —
**L0**, не импортирует ничего из `models/`; `openrocket/` — **L1**, импортирует `config/
geometry.py` вниз, никогда наоборот. Такое направление и тест `tests/test_layering.py::
test_no_module_under_src_imports_a_higher_layer_than_its_own` жёстко запрещают обратный импорт.
Поэтому `body_radius_at`/`wetted_area_body` остаются approximation (конус для любой формы) — как
и было после RP-017 — до тех пор, пока будущий L1-потребитель (`nose_wave.py`, `normal_force.py`,
`buildup.py`) не станет сам читать `VehicleGeometry.nose`'s raw fields и звать `shapes.py`
напрямую. Диапазоны `shape_parameter` по форме (`SHAPE_PARAMETER_RANGES`) добавлены в
`config/geometry.py` самостоятельно (без импорта `shapes.py`) — `conical`/`ellipsoid` зафиксированы
на `0.0` (не "unconstrained"), остальные четыре — `[0, 1]`. Ogive с `kappa>0` — задокументированная
аппроксимация (линейный блендинг к конусу), НЕ настоящая secant-ogive формула OpenRocket — см.
ниже почему.

---

Notes for whoever implements RP-022 (and later tickets) consuming `shapes.py` and the per-shape
`shape_parameter` ranges RP-018 landed.

### The layering conflict — read this first

RP-018's own ticket text (and RP-017's own module docstring in `config/geometry.py`, written
before this ticket) both describe making `VehicleGeometry.body_radius_at`/`wetted_area_body`
"dispatch to `shapes.py` for the nose instead of always using the cone formula." **This directly
contradicts `architecture-openrocket-aero.md` §5.1** (lines 405-409 as of this ticket):

> Layering (`tools/layers.py`, Seam 4): `config/geometry.py` is **L0** — pure data plus
> arithmetic on its own fields, importing nothing from `models/`. The `openrocket/` subpackage
> is **L1** — it may import `config/geometry.py` (downward) ... and nothing else from the
> project.

`tools/layers.py`'s `LAYER_OF_MODULE` has `config=0`, `models=1`; `tests/test_layering.py::
test_no_module_under_src_imports_a_higher_layer_than_its_own` is a real-tree guard in the default
`pytest` run that would fail the instant `config/geometry.py` imported anything from
`models/aerodynamics/openrocket/`. There is no allow-list mechanism for upward imports in
`tools/layers.py` (only `ALLOWED_L0_TO_L4_IMPORT_EXCEPTIONS`, which is about L0-L4 reaching
*outward* to L5/stdlib I/O, not about layer-direction exceptions).

**Resolution taken**: followed the architecture doc's explicit, already-decided statement over
the ticket text's "may need" suggestion. `shapes.py` built exactly as specified (L1, pure,
imports only `config.geometry.NoseShape` downward). `config/geometry.py`'s `body_radius_at`/
`wetted_area_body` were **not** touched beyond their module-docstring comments (updated to state
*why* they stay cone-only, rather than "RP-018 hasn't landed yet"). The regression check the
ticket asked for ("validate shapes.py's conical path against RP-017's cone-only path") was done
the other direction instead: the test file imports both `shapes.py` and `VehicleGeometry`
directly and compares their conical outputs — it does not require `config/geometry.py` itself to
import `shapes.py`.

**Implication for RP-022 and later**: `VehicleGeometry.wetted_area_body`/`body_radius_at` are
still the cone-only approximation for every shape except `"conical"`. If `nose_wave.py`/
`normal_force.py`/`buildup.py` (or RP-022's Stoney-table consumer) need the *exact* wetted
area/volume/radius for a non-conical nose, read `geometry.nose.shape`/`shape_parameter`/
`length`/`base_diameter` directly and call `shapes.radius_at`/`wetted_area`/`enclosed_volume`/
`planform_area` yourselves (that's legal — your module is L1 too, calling another L1 module
sideways is fine; only L0-importing-L1 is banned) rather than trusting
`geometry.wetted_area_body` for anything beyond `shape="conical"`. If this turns out to be too
awkward in practice (e.g. many call sites all re-deriving the same four raw fields), that's a
case for `decision_required` back to the architect — possibly `VehicleGeometry` itself should
grow an L1 "exact" sibling type, or `shapes.py` should move to L0. Do **not** silently resolve it
by having `config/geometry.py` import `models/` — that will break
`test_no_module_under_src_imports_a_higher_layer_than_its_own` immediately.

### `shapes.py`'s six shape formulas — what's exact, what's approximate

- **conical**: exact, trivial linear taper. Closed forms for `wetted_area`/`enclosed_volume`/
  `planform_area` exist and are used ONLY as this module's own regression target in
  `tests/unit/models/aerodynamics/test_openrocket_shapes.py` — the public functions always run
  the `scipy.integrate.quad` path, for every shape including `conical`, per the architecture's
  own "a closed form is used where one exists ... and the quadrature path is tested against it"
  framing (i.e. the test is evidence the quadrature machinery itself is correct, not a shortcut
  inside the implementation).
- **ogive**: `parameter=0` is the standard tangent-ogive closed form (exact — `r(0)=0` by
  construction). **`parameter>0` is NOT OpenRocket's own secant-ogive blend.** A true secant
  ogive (`rho != rho_tangent`) does not pass through `r(0)=0` for any `rho` other than the tangent
  value — it has a blunt, non-zero tip instead, which conflicts with the `r(0)=0` nose contract
  every other shape (and `VehicleGeometry.body_radius_at`'s own nose branch) relies on. Rather
  than break that contract, `shapes.py` implements `parameter>0` as a **linear blend** between
  the tangent-ogive radius and the conical radius (`parameter=1` reduces exactly to `conical`,
  not to a "full secant ogive"). This is a documented approximation per the ticket's own
  permission to do so ("if you need the exact OpenRocket blend formula and can't derive it
  cleanly, implement the standard tangent ogive closed form for kappa=0 and documented
  approximate secant blending for kappa>0, and note the limitation"). If a later ticket needs
  OpenRocket's actual secant-ogive formula, it will need to either accept a non-zero nose-tip
  radius for `kappa>0` (a real design change to the shared `r(0)=0` contract) or find
  OpenRocket's own documented parameterization (not found in this ticket's available sources —
  `openrocket-aero-proposal.md` does not spell out the secant blend, only the tangent case via
  the LD-Haack citation pattern it uses for other shapes).
- **ellipsoid**: exact, no free parameter (pinned to `0.0` in `SHAPE_PARAMETER_RANGES`).
- **power**: exact, `n` in `[0, 1]`. `n=0` degenerates to a flat cylinder cap (radius jumps to
  `base_radius` for any `x>0`); not specially rejected, just a legal (if visually odd) edge case.
- **parabolic**: exact, `k` in `[0, 1]`; `k=0` reduces exactly to the conical profile (tested).
- **haack**: exact, `C` in `[0, 1]`; `C=0` is LD-Haack/Von Karman, the shape the user's own three
  MATLAB reference vehicles all use (ticket text). Kept at `[0, 1]` rather than widening to allow
  negative `C` — no techdoc evidence in this ticket's scope demanded negative `C`, and the
  ticket's own placeholder was `[0, 1]`; revisit if a later ticket's techdoc reading finds
  otherwise.

`wetted_area`'s arc-length integrand needs `dr/dx`; every shape's derivative was derived
analytically (not finite-difference) — `power` and `haack` both have a derivative that blows up
near `x=0` for interior shape-parameter values (a real, integrable singularity: the radius
profile itself stays bounded, only its slope does not). `scipy.integrate.quad`'s Gauss-Kronrod
rule does not evaluate exactly at the interval endpoints, so this has not caused a `ZeroDivisionError`
or `OverflowError` in testing — confirmed by running the test suite with `-W error::Warning`
(no `IntegrationWarning` raised either). If a future caller ever evaluates `_radius_derivative`
directly at `x=0` or `x=length` (currently a private function, not part of the public surface),
guard it the same way `_haack_radius_derivative` already does (`sin_theta == 0.0` short-circuit).

### `SHAPE_PARAMETER_RANGES` (`config/geometry.py`)

Replaces RP-017's generic `[0.0, 1.0]` placeholder:

```python
SHAPE_PARAMETER_RANGES: dict[NoseShape, tuple[float, float]] = {
    "conical": (0.0, 0.0),
    "ogive": (0.0, 1.0),
    "ellipsoid": (0.0, 0.0),
    "power": (0.0, 1.0),
    "parabolic": (0.0, 1.0),
    "haack": (0.0, 1.0),
}
```

`conical`/`ellipsoid` are pinned to the single value `0.0` (not left unconstrained) — both
ignore `shape_parameter` entirely in `shapes.py`, and the ticket explicitly allowed either choice
("fix it to 0 or leave unconstrained — document your choice"); pinning was chosen so a caller
cannot pass a `shape_parameter` that silently does nothing while looking meaningful (e.g.
`shape="conical", shape_parameter=0.7` would otherwise validate and be quietly ignored
everywhere). Enforced via a `model_validator(mode="after")` on both `NoseCone` and `Transition`
(field-level `ge`/`le` can't vary by a sibling field's value), reusing a shared
`_validate_shape_parameter(shape, parameter)` helper.

This table lives in `config/geometry.py` itself (L0), not in `shapes.py` (L1) — same layering
reasoning as above: if `shapes.py` needs its own copy of the ranges for some reason, it may
import `SHAPE_PARAMETER_RANGES` from `config.geometry` downward (that direction is fine), but
`config/geometry.py` must never import from `shapes.py`.

### Where things live

- `src/rocket_physics/models/aerodynamics/openrocket/__init__.py` — minimal, re-exports `shapes`
  module plus `radius_at`/`wetted_area`/`enclosed_volume`/`planform_area` directly.
- `src/rocket_physics/models/aerodynamics/openrocket/shapes.py` — the six shapes, both
  `_radius_at`/`_radius_derivative` dispatch tables keyed by `NoseShape`, and the three
  quadrature-based integral functions.
- `tests/unit/models/aerodynamics/test_openrocket_shapes.py` — per-shape boundary/monotonicity/
  hand-computed-numeric tests, the conical closed-form cross-check, and the regression check
  against `VehicleGeometry.body_radius_at`/`wetted_area_body`'s cone-only path.
- `tests/unit/config/test_geometry.py` — extended with per-shape `shape_parameter` range tests
  (accepting and rejecting cases for every shape).
- `tests/test_package_structure.py` — `EXPECTED_LAYER_DIRS` gained
  `"models/aerodynamics/openrocket": "L1"` (RP-001's own directory-skeleton regression guard;
  it fails loudly the moment a new `src/` directory isn't accounted for there).

### `Implements:` decision

No `Implements: eq:...` docstring lines were added anywhere in `shapes.py` — the matching
`.tex` edits are RP-032's job (later ticket, per this ticket's own instructions), and
`tests/test_model_docs.py`'s assertion 1 (`missing_doc_labels`) would fail immediately if a
label were cited with no matching `\label{}` in `dev/docs/latex/`. Plain prose docstrings/code
comments cite the formulas' provenance (Wikipedia nose-cone-design conventions, the ticket's own
`openrocket-aero-proposal.md` §6.4 citation for Haack) instead.
