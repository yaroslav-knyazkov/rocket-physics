## Кратко (RU)

Независимая проверка RP-018 (`shapes.py` — профили радиуса/площади/объёма для 6 форм носового
конуса, OpenRocket component-buildup). **Вердикт: PASS.** 0 blocker, 0 major, 1 minor, 1 nitpick.
Все 6 формул пересчитаны вручную/численно (включая внутренние точки, не только границы) —
совпадают со спекой, включая Haack C=0 = LD-Haack/Von Karman (объём = половина объёма цилиндра,
известный литературный факт). Границы `r(0)=0`/`r(L)=base_radius` подтверждены независимо для
всех форм и всех параметров, включая ogive при `parameter>0` (блендинг, не настоящий secant-ogive
— задокументированное отступление, подтверждено корректно реализованным и корректно описанным).
Квадратура против замкнутой формы для conical совпадает с точностью ~1e-16. Производные (нужны
для wetted_area) перепроверены конечными разностями для всех 5 неконических форм — совпадают.
Layering подтверждён руками: `config/geometry.py` не импортирует из `models/`; `shapes.py`
импортирует только `config.geometry.NoseShape` + stdlib/scipy. `body_radius_at`/`wetted_area_body`
— побайтово то же поведение, что в RP-017 (diff показывает изменения только в докстрингах).
Валидатор `SHAPE_PARAMETER_RANGES` — свои тест-кейсы подтверждают точную границу `[0,0]` для
conical/ellipsoid и `[0,1]` для остальных четырёх. Полный прогон `pytest` (482 passed), ruff
check/format, mypy (advisory), `test_layering.py`/`test_package_structure.py`/`test_model_docs.py`
— все зелёные. `Implements:` в `shapes.py` отсутствуют, как и заявлено.

Единственная находка: приватная `_radius_derivative` для `power` не защищена от деления на ноль
при `x=0` (в отличие от `haack`, у которой есть guard `sin_theta == 0.0`) — подтверждён
`ZeroDivisionError` при прямом вызове. Не достижимо через публичный API (узлы Gauss-Kronrod у
`quad` строго внутренние, подтверждено прогоном с `warnings.simplefilter("error")` по экстремальным
параметрам — ни одного предупреждения/исключения). Разработчик сам отметил этот разрыв в
`rp018-notes.md` как известный пробел для будущего — не новая находка, но стоит занести в backlog
на защиту симметрично haack. Классифицировано как minor.

---

# QA report — RP-018 (nose/transition shape profiles)

**Verdict: PASS.** Independent re-derivation of all 6 shape formulas, boundary conditions,
quadrature-vs-closed-form cross-check, finite-difference derivative cross-check, layering audit,
validator audit, and full regression all confirm the implementation matches the spec and the
developer's own disclosure in `dev/docs/rp018-notes.md` is accurate. 0 blocker, 0 major, 1 minor,
1 nitpick.

## 1. Shape formulas — independent verification

Ran an independent Python script (not the developer's test file) importing `shapes.py` directly
and comparing against hand-derived/literature formulas at multiple interior points per shape (not
just endpoints).

- **conical**: `r(x) = base_radius * x / length`. Hand-checked at `x=L/2 -> R/2`. Exact.
- **ogive**: `parameter=0` independently re-derived from the tangent-ogive closed form
  (`rho = (R^2+L^2)/(2R)`, `r(x) = sqrt(rho^2-(L-x)^2) + R - rho`) — matches to 1e-9 at 5 interior
  points. `parameter=1` reduces exactly to the conical profile at 5 interior points (matches to
  1e-9). `r(0)=0` holds for every tested `parameter` in `{0, 0.3, 0.7, 1.0}`, confirming the
  linear-blend design keeps the nose-tip contract for all blend fractions, not just the endpoints.
  This matches the documented approximation in `rp018-notes.md` exactly — the blend is correctly
  implemented, and correctly disclosed as not-OpenRocket's-true-secant-formula.
- **ellipsoid**: `r(x) = R*sqrt(1-((L-x)/L)^2)`. Hand-checked at `x=1.5` (`L=2, R=0.3`): expected
  `0.29047375...`, actual matches to 1e-12.
- **power**: `r(x) = R*(x/L)^n`. Hand-checked at `n=0.5, x=0.8`: expected `0.18973665...`, actual
  matches to 1e-12.
- **parabolic**: `r(x) = R*(2*frac - k*frac^2)/(2-k)`, `frac=x/L`. Hand-checked at `k=0.5, x=1.0`:
  expected `0.175`, actual matches to 1e-12. `k=0` reduces exactly to conical at 5 interior points
  (confirmed, matches ticket's test claim independently).
- **haack**: re-derived the full formula `r(x) = (R/sqrt(pi))*sqrt(theta - sin(2*theta)/2 +
  C*sin(theta)^3)`, `theta = arccos(1-2x/L)` as its own standalone function and compared against
  `shapes.py` at `C in {0, 0.3, 0.7, 1.0}` x 5 interior points each — all match to 1e-9. Confirmed
  this is *exactly* the formula cited in `openrocket-aero-proposal.md` §6.4 (lines 666-667: `y(x)
  = (R/sqrt(pi)) sqrt(theta - sin(2theta)/2 + C sin^3(theta))` with `C=0` = LD-Haack/Von Karman).
  **C=0 literature cross-check**: a Von Karman (LD-Haack, C=0) nose's enclosed volume is a known
  literature fact — exactly half the volume of the circumscribing cylinder (`pi*R^2*L`). Computed
  `enclosed_volume("haack", 0.0, L, R)` via the module's own quadrature path:
  `0.2827433388...` vs `0.5 * pi*R^2*L = 0.2827433388...` — matches to better than 1e-3 relative
  (well inside quad's tolerance). This independently confirms the `C=0` claim is correct, not just
  self-consistent.

## 2. Boundary conditions

Independently evaluated `radius_at(shape, parameter, length, base_radius, x)` at `x=0` and
`x=length` for all 6 shapes across multiple `parameter` values (0.0001, 0.3, 0.7, 0.9999, plus
exact 0/1 where legal) — `r(0)` is `0.0` to the float ULP and `r(length)` is `base_radius` to
~1e-15 relative in every case, including every tested `ogive` blend fraction. No shape/parameter
combination violates the nose-tip contract. Matches the claim in `rp018-notes.md`.

## 3. Quadrature-vs-closed-form cross-check (conical)

Called the public `enclosed_volume`/`wetted_area`/`planform_area` for `shape="conical"` (the
actual `scipy.integrate.quad` path, not a shortcut) and compared against the closed forms quoted
in the module's own docstrings:

| Quantity | Quadrature | Closed form | Abs diff |
|---|---|---|---|
| `enclosed_volume` | 0.18849555921538755 | `pi*R^2*L/3` = 0.1884955592153876 | 5.6e-17 |
| `wetted_area` | 1.9060433835673813 | `pi*R*sqrt(R^2+L^2)` = 1.9060433835673816 | 2.2e-16 |
| `planform_area` | 0.3 | `R*L/2` = 0.3 | 0.0 |

All well within `quad`'s default tolerance, confirming the §13 "closed form... and the quadrature
path is tested against it" decision is genuinely honored (the quadrature machinery itself is
exercised, not bypassed, for the one shape with an independent closed-form check).

## 4. Derivative / singularity probing

Confirmed the developer's claim that the public integral functions (`wetted_area`,
`enclosed_volume`, `planform_area`) never raise or warn at extreme shape-parameter values:

- Ran `power` and `haack` at `parameter` in `{0.0, 1e-12, 1-1e-12, 1.0}` through `wetted_area`/
  `enclosed_volume` with `warnings.simplefilter("error")` active (so even an `IntegrationWarning`
  would raise) — all 8 combinations completed with finite, reasonable values, zero exceptions,
  zero warnings. Confirms the "Gauss-Kronrod nodes are strictly interior" claim in
  `rp018-notes.md` holds for the actual public surface.

**New finding (minor) — private `_radius_derivative` is NOT symmetrically guarded.** Calling the
private `_radius_derivative("power", parameter, length, base_radius, x=0.0)` directly for any
interior `parameter` in `(0, 1)` (e.g. `1e-12`, `0.5`, `0.9999999999`) raises
`ZeroDivisionError: 0.0 cannot be raised to a negative power` — because
`_power_radius_derivative` computes `(x/length)**(parameter-1)` with no guard, unlike
`_haack_radius_derivative`, which short-circuits at `sin_theta == 0.0` (i.e. `x=0`/`x=length`).
Confirmed `haack` does NOT raise at the same boundary (`derivative=0.0`); `power` does. This is
not a surprise finding exactly — `rp018-notes.md` itself says: *"If a future caller ever evaluates
`_radius_derivative` directly at `x=0` or `x=length`..., guard it the same way
`_haack_radius_derivative` already does"* — i.e. the developer already knew `power` lacks this
guard and left it as a documented gap rather than fixing it now. I independently reproduced the
exact failure mode predicted. Since `_radius_derivative` is private, not reachable through
`quad`'s node placement in the current public surface, and the gap is explicitly disclosed with a
recommended fix, this is **not a blocker** — but it is a real, reproducible asymmetry between two
sibling private functions that should be closed before any future ticket starts calling
`_radius_derivative` directly (as `rp018-notes.md` itself anticipates RP-022+ might). Recommend a
one-line backlog item for the ticket that first needs direct derivative access.

No `OverflowError` or `RuntimeWarning` triggered anywhere, including boundary probing at `x` within
`1e-12` of `0`/`length` for both `power` and `haack` (away from the exact endpoint).

## 5. `SHAPE_PARAMETER_RANGES` validator — independent test cases

Built my own `NoseCone`/`Transition` construction cases (not re-running the developer's test
file) through the real pydantic `model_validator`:

- `conical`: `0.0` accepted; `0.0001`, `-0.0001`, `1.0` all rejected. Confirms the range is pinned
  to the single value `0.0`, not merely "near zero" or "unconstrained".
- `ellipsoid`: `0.0` accepted; `0.5` rejected. Same pinning confirmed.
- `ogive`/`power`/`parabolic`/`haack`: `0.0` and `1.0` both accepted (inclusive bounds); values
  just outside (`-0.0001`/`1.0001`, `-0.1`/`1.1`, `1.5`, `-0.01`/`1.01`) all rejected. Interior
  value `0.5` accepted for `ogive`.
- Cross-checked both `NoseCone` and `Transition` independently (`Transition.shape="conical"` with
  `shape_parameter=0.5` rejected; `Transition.shape="haack"` with `shape_parameter=0.5` accepted).

All 21 constructed cases behaved exactly as expected. No gaps found.

## 6. Layering audit

Ran `grep -n "^import\|^from"` on both files myself:

- `src/rocket_physics/config/geometry.py`: imports only `math`, `typing.Literal`, `pydantic`,
  `rocket_physics.config._base.ConfigModel`. **Nothing from `models/`.** Confirmed clean.
- `src/rocket_physics/models/aerodynamics/openrocket/shapes.py`: imports only `__future__`,
  `math`, `collections.abc.Callable`, `scipy.integrate.quad`, and
  `rocket_physics.config.geometry.NoseShape`. **Nothing else from the project.** Confirmed clean,
  matches the L1-importing-L0-downward rule exactly.
- Diffed `config/geometry.py` between the pre-RP-018 commit (`fed4ae3`) and this commit
  (`b33b36f`): the diff shows **only** docstring/comment changes plus the net-new
  `SHAPE_PARAMETER_RANGES` table, `_validate_shape_parameter` helper, and the two
  `model_validator` methods on `NoseCone`/`Transition`. `body_radius_at` and `wetted_area_body`'s
  bodies are **byte-for-byte unchanged** — confirms the claim that these remain the exact RP-017
  cone-only behavior, not silently weakened or altered.

## 7. Regression

All run independently in this worktree (`D:/Projects - Ongoing/rocket-physics-2-worktrees/openrocket-aero`):

| Command | Result |
|---|---|
| `uv run pytest` (default addopts, excludes perf/crosscheck/validation) | **482 passed** |
| `uv run pytest tests/test_model_docs.py tests/test_layering.py tests/test_package_structure.py` | **69 passed** |
| `uv run ruff check .` | All checks passed |
| `uv run ruff format --check .` | 143 files already formatted |
| `uv run mypy src/rocket_physics/models/aerodynamics/openrocket/shapes.py src/rocket_physics/config/geometry.py` | Success: no issues found |

## 8. `Implements:` labels

`grep -n "Implements:" src/rocket_physics/models/aerodynamics/openrocket/shapes.py` — **no
matches**. Confirms the developer's claim that the doc-label cross-check (RP-032's job) was
genuinely deferred, not silently skipped with stale/incorrect labels left behind.

## Findings summary

| # | Severity | Finding |
|---|---|---|
| 1 | minor | `_power_radius_derivative` (private) raises `ZeroDivisionError` when called directly at `x=0` for interior `parameter` values, unlike `_haack_radius_derivative` which guards the same boundary. Not reachable via the public API (`quad`'s Gauss-Kronrod nodes are strictly interior, confirmed by probing). Already disclosed as a known gap in `dev/docs/rp018-notes.md` with a recommended fix for whoever first calls `_radius_derivative` directly — recommend tracking as a backlog item rather than blocking this ticket. |
| 2 | nitpick | `models/aerodynamics/openrocket/__init__.py`'s `__all__` (currently `["shapes", "radius_at", "wetted_area", "enclosed_volume", "planform_area"]`) is a strict subset of the architecture doc's §5.3 target list (which includes `FlowReference`, `DragBreakdown`, etc. from later tickets) — expected and correct for ticket 2 of 17, not a defect; noting only so a later-ticket reviewer doesn't mistake the final §5.3 list for "this ticket's job". |

## Layering / scope verdict

The developer's resolution documented in `dev/docs/rp018-notes.md` — declining to wire
`VehicleGeometry.body_radius_at`/`wetted_area_body` to `shapes.py` because that would require
`config/geometry.py` (L0) to import `models/` (L1), in favor of the architecture doc's explicit,
tested layering rule — was executed correctly and exactly as described. No silent weakening
found: `body_radius_at`/`wetted_area_body` are provably unchanged (diff above), the layering
boundary is provably clean (grep above), and `shapes.py` is provably self-contained (grep above).

## Pass/fail counts (this QA session's own independent runs)

- `uv run pytest`: 482 passed, 0 failed.
- `uv run pytest tests/test_model_docs.py tests/test_layering.py tests/test_package_structure.py`: 69 passed, 0 failed.
- `ruff check` / `ruff format --check`: clean.
- `mypy` (advisory) on changed files: clean.
- Independent numeric verification scripts (formulas, boundaries, quadrature cross-check,
  finite-difference derivatives, validator cases, singularity probing): all pass except the one
  minor finding above.
