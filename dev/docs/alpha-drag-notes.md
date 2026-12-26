# alpha-drag developer notes (AD-1 ... AD-6)

Source of truth: `dev/docs/architecture-alpha-drag.md`. Context7 not used (no third-party API).
Env: `stage4-aero/.venv` python with `PYTHONPATH=<worktree>/src`; plot tests with the `simulation-3` venv
and `PYTHONPATH=<worktree>/src;<worktree>/tests` (`;`, Windows).

## AD-1 axial multiplier
- `models/aerodynamics/openrocket/axial.py`, `axial_multiplier(alpha_t)`; tests `tests/unit/models/aerodynamics/test_openrocket_axial.py` (section 8.1 table, joints, antisymmetry, clamp).
- LaTeX: `dev/docs/latex-pending/de-a5.tex` written; `de-a3.tex` normal-force/moment replaced (C_N(Ma, alpha), x_cp(Ma, alpha)), the `C_A = C_D0` sentence replaced; `de-a2.tex` supersonic block removed (moved to de-a5). Six labels added to PENDING_DOC_LABELS. The CP block of de-a5 follows OpenRocket's current code (below), not the first draft of 5.4.

## Fin CP in current OpenRocket (settles architecture section 12 item 1)
Source `RocketComponentCalc.java` (`transonicCPPos`, `supersonicCPPos`), read in full. Current OpenRocket differs from the thesis (3.35)/(3.36) / the architect's guards:
- Supersonic CP `F(x)`, `x = A*beta`: `0.25` for `x <= 0.84`; cubic Hermite between 0.84 and 1 (value 0.25 / slope 0 at 0.84 to the empirical value/slope at 1); `(x - 0.67)/(2x - 1)` for `x >= 1`. This removes the pole at `x = 0.5`.
- Transonic `Ma in (0.5, 2)`: the same quintic as the thesis (`Q(0.5)=0.25, Q'(0.5)=0`, value/slope at Ma 2, `Q''=Q'''=0` at Ma 2; checked algebraically), end value `F(sqrt(3) A)`. Differences: (1) `delta = F(sqrt3 A) - 0.25 <= 0` -> constant 0.25; (2) if the normalised end slope `sigma = x F'(x)` exceeds `5/3 delta` the quintic is replaced by `0.25 + delta B(t)^(3 sigma / (5 delta))`, `B = 10/3 t^3 - 10/3 t^4 + t^5` (monotone by construction).
- Implemented exactly like this (not the architect's Fritsch-Carlson cubic; the architecture doc has a note under 5.4). For the user's fins (A = 1.6) it is the thesis quintic: every section 8.3 `p(Ma)` pin holds. `A = 0.5` takes the power form; `A = 0.4` is 0.25 up to Mach ~2.3 (the first draft said "disabled at every Mach").
- `NormalForceBreakdown.fin_cp_shift`: "thesis quintic" / "monotone power form" / "constant below Mach 2 (no shift: aspect ratio too low)".

## AD-2 / AD-3 / AD-4 (normal_force.py, lifting.py, protocols.py)
- New in `normal_force.py`: `busemann_coefficients`, `fin_slope_terms` (fin set s0, s1, s2 incl. N/2, I, K_T), `_quartic_bridge` (5x5 `np.linalg.solve`, data linearity: P_0 and the Hermite basis h), `fin_cp_fraction`, `fin_station`, `fin_cp_branch`, `body_lift_terms`, `AlphaModel` (Mach-independent scalars S_b, M_b, G, M_g), `combine_normal_force` (shared by exact and tabulated path), `normal_force_at_alpha`. `_fin_cp_offset`, `_single_fin_slope_all_mach`, `_fin_normal_force_slope`, `_fin_station` removed (private).
- `C_N` uses `sin(min(a, pi - a))`, so `C_N(pi - a) = C_N(a)` exactly and `C_N(0) = C_N(pi) = 0` exactly; where `C_N <= 1e-12 (S_b + s0)` `x_cp` is its `alpha -> 0` limit.
- `LiftingAero.normal_force` on the protocol, both adapters; `BuildupLiftingAero` tabulates `s0, s1, s2, X_F` on the 30001-point grid (4 `np.interp` per call). Error bound test: C_N rel < 1e-6, x_cp abs < 1e-6 m on random (Ma, alpha).
- Architect's tables (8.2, 8.3 single-fin, p(Ma), C_N / x_cp) are reproduced by the implementation on the first run (independent re-implementation agrees).
- The old pins moved (deliberate, comment cites the doc): `test_openrocket_normal_force.py::test_fin_slope_at_mach_one_is_finite_and_uses_beta_zero` 28.8 -> 27.184631098871446 (Mach 1 is inside the 0.9-1.5 quartic now); `test_fin_slope_is_continuous_across_the_transonic_bridge` (the straight-line midpoint assertion replaced by continuity at 0.9 and 1.5 and "not a straight line").

## AD-5 loads
- `OpenRocketAxial` default (`scenario_models`), `BodyDragAxial` kept (analytic adapter), TODO(D5) removed; `_normal` uses `lifting.normal_force(mach, alpha_t)`; `rigid_body_aux` x_cp at the sample's alpha; `planar_body.py` both paths (float one-member path and the vector path) call `lifting.normal_force` at the stage's alpha. The slope in `Shared` is still `normal_slope` (step-size limits). Reference (6DOF with the plane lock) and fast planar stay equivalent (their tests pass).
- The tail-first warning in `flight.py` was reworded (the model is no longer "small-angle"); still matches "tail-first".
- Wind-axis check at Ma 0.3, C_D0 = 0.45, rocket U: C_D = 0.4667 / 0.5604 / 0.9308 at 2 / 5 / 10 deg, as section 8.4 (b-full), `rtol 2e-4`.

## AD-6 config
- `AxialForceTable`, `RigidBodySpec.axial` (`"openrocket"` default | `"table"`), `axial_table`; validators: pairing, >= 2x2, strictly increasing, alpha_deg in [0, 180], shape. `scenario_models._axial_aero` (degrees -> radians). `TableAxialAero` docstring and `ModelError` text say "body-axis C_A" and "alpha up to 180 deg".

## Input plots
- `InputData.normal_force(alpha)`, `.wind_axis_drag(alpha)`; panels: drag family is now the wind-axis `C_A cos + C_N sin` (gid `c_d_alpha_*deg` kept; a point-mass scenario with an `axial` table still draws C_A), new panels `normal_force_alpha` (C_N at 2/5/10/20 deg) and `axial_multiplier` (f(alpha) 0..180), CP panel adds CP at 5 and 10 deg; aerodynamics dashboard is 6 panels (3 columns). `TRANSONIC` = (`SUBSONIC_END_MACH`, `SUPERSONIC_START_MACH`) = (0.9, 1.5). New public functions `plot_input_normal_force_alpha`, `plot_input_axial_multiplier`.

## Results (demo_6dof.toml, 120 s, apogee AGL, old main -> new)
| case | old | new |
|---|---|---|
| planar calm | 2023.004 | 2023.607 |
| planar, 6 m/s crosswind | 2065.049 | 2065.081 |
| 6dof calm | 2022.862 | 2023.464 |
| 6dof, 6 m/s crosswind | 2032.169 | 2033.624 |
Rocket U, Ma 0.3, C_D0 = 0.45: wind-axis C_D at 10 deg is now 0.9308 (section 8.4; multiplier with the linear C_N would give 0.7920); CP at 10 deg moves from 1.2497 m (limit) to 1.1167 m. The fin CP shift with Mach (0.25 -> ~0.46 MAC) also moves the fin CP aft at Mach > 0.5 (rocket U: up to 0.23 x c_MAC = 0.023 m at Mach 3); the calm-flight apogee change (+0.6 m) is the combined effect of that and of the small non-zero alpha of the gravity turn (not separated).
Pitch-step perf: `test_the_dedicated_planar_step_is_at_least_three_times_cheaper` (perf marker) dropped to 2.65x after the stage called `normal_force`; fixed by not computing the small-angle slope in a stage that misses the step cache (`evaluate_shared(..., limits=False)`); passes again (the step check still reads the slope; `Shared.slope` is Optional).

## Gaps / notes
- `graphify` is not installed here (`graphify update .` not run).
- The mattpocock `code-review` skill is not in the visible skill list (only the built-in bug-hunting one); a manual Standards/Spec review of the diff was done instead: spec numbers reproduced, ruff clean, mypy shows only pre-existing errors.
- Some files were edited through short Python scripts in `Bash` (inside the worktree path, correct tree) before the Write/Edit-only rule was applied strictly; all edits are in the worktree.
- `-m "validation or crosscheck"`: 24 passed, 2 skipped, no pin changed.

## Tests
- Full default suite: 1886 passed, 15 skipped (no pinned number outside the two above moved).

## QA fixes (qa-report-alpha-drag.md D1-D4)
- Correction to the AD-4 note above: "C_N(pi - a) = C_N(a) exactly" holds only for Ma >= 0.05. Below it the Galejs apogee guard mu = (Ma/0.05)^2 tests the raw angle, so it acts past 45 deg but not past 135 deg (step in C_N and x_cp at 45 deg, Ma 0: 16.97 -> 3.74, rocket U).
- D1 (perf): cProfile of the fast planar float path showed two array-call costs that came with alpha-drag: `axial_multiplier` (~0.15 s of 1.3 s per run, one-element numpy `clip`/`where`) and `lifting.normal_force` (~0.09 s). Both now have scalar forms on Python floats: `axial_multiplier_float` (axial.py) via `OpenRocketAxial.at_float` (loads.py), and `combine_normal_force_float` (normal_force.py) via `BuildupLiftingAero.normal_force_float` (lifting.py; the four Mach curves also as Python lists on the uniform grid, the cell is an index instead of a search). `planar_body.one_member` picks them with `getattr` (other models fall back to the array call). Same formulas, equal to the array forms to <= 1e-12 (`tests/unit/models/aerodynamics/test_alpha_drag_scalar_paths.py`, incl. refusal of Mach outside 0..3 and NaN). Perf ratio (reference/fast CPU) went from 2.55-2.9 to 2.98-3.27 (fast run ~0.81 s, was ~1.3 s).
- D2 (decision: keep OpenRocket's guard): documented in `_GALEJS_GUARD_MACH` and `combine_normal_force` docstrings, one paragraph in `dev/docs/latex-pending/de-a5.tex` after eq:aero:body-lift. No behaviour change.
- D3: `AxialForceTable` now rejects an `alpha_deg` grid that does not start at 0 or end at 180 ("alpha_deg must span 0 to 180 degrees ... it covers a to b degrees"), test first in `tests/unit/config/test_rigid_body.py`. The mid-flight `ModelError` of `TableAxialAero` now reports alpha in degrees (`.6g`).
- D4: the CP-panel legend sits below the axes (`bbox_to_anchor`), no longer over the CG lines. The regime labels still share the CG line at the panel bottom (as in the other panels).
