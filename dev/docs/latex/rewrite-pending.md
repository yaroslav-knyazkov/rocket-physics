# Rewrite pending — deferred items

Running log of items deliberately left open during the prose-trimming rewrite pass of
`dev/docs/latex/`. Collected here for a final cross-file "does everything still hold
together" pass once all sections are done. Not a report — short entries only.

## TARGET STRUCTURE (2026-12-19, user's direction) — applies to every later edit

User's words: "bring back the definitions of forces into the dynamics parts (out of models).
within models I would try to use solely equations with explanaitons and some explaination (as if
where it came from) and whta it means with analysis going to separate section."

Interim pass done 2026-12-19, mapping and judgment calls in `dev/docs/latex-interim-notes.md`.
Ticked = done in that pass, not yet reviewed by the user.

- [x] **Dynamics** (`systems/`): defines each force and moment (weight, thrust, aerodynamic) as a
  vector, then the equations of motion that use them. (`forces.tex`, `flight.tex`)
- [x] **Models** (`models/`): equations only, each with a short note on where it comes from and
  what it means. No force definitions, no analysis.
- [x] **Analysis** (`analysis/`): everything derived from the models, e.g. static stability.
- [x] Equations must serve two uses: written so they can be coded and integrated numerically, and
  in a form that analysis (static stability and similar) can be run on. (3DOF written out in
  components, then linearised in `stability.tex`)
- [x] **Pass 2 (2026-12-19):** QA minors M-1 to M-17 fixed; aerodynamics component build-up written
  into `models/aerodynamics.tex` (ticket RP-032, LaTeX part), with `eq:mass:cm`,
  `eq:atmosphere:viscosity`, `eq:aero:static-margin`. All new `eq:aero:*` labels are `\notsim{coded
  on the stage 4 branch}` until that branch merges. **Done after the merge (vector-core):** the `Implements:`
  lines were added and those markers removed; list in `latex-interim-notes.md`, "Labels to connect after merge".
  Open in the text: `\restodo` for the Mach 0.8 fit, the `C_3` tables against Stoney, the damping
  coefficients.
- [ ] Wording: simpler and more human. First pass done; the user will give details in a later prompt.
  Not touched: `appendix/constants.tex` prose, `numerical/` to-do texts, two-body parachute.
- [x] **To-do section**: `backlog/backlog.tex` is now the one grouped list of everything missing.
- [ ] Build the PDF and look at it. LaTeX was not installed; checks were text-level only.

Two additions by the user the same evening: "derive the terrain explanation and add todos as to
what to introduce later. when it comes to corolis effect it can be removed and replaced ith
frames".

- [x] **Terrain** (new section, `systems/terrain.tex`). Interpretation, **still to be confirmed by
  the user**: the ground under the rocket. Derive altitude above sea level vs above ground,
  `h_AGL = h - h_ground(x, y)`, and the impact condition `h_AGL = 0` on a descending path. Flat
  ground at site elevation is the current case. Correction: the library has no impact metric at all,
  so impact must be read from the finished run by the caller.
- [x] **Terrain, to introduce later** (list as to-dos in the report): sloped ground, elevation
  map lookup, stopping the run at impact, terrain on the curved Earth, effect on the wind profile
  near the ground. (The second reading, terrain roughness in the wind profile, is in
  `models/atmosphere.tex`, Wind.)
- [x] **Coriolis: decided.** Remove `systems/noninertial.tex` (Coriolis/centrifugal corrections)
  and put the frames section in its place: integrate in the fixed frame, convert to the launch-site
  frame for output. Fix its `\input`, references and any `Implements:` label. This supersedes the
  "rework or keep as a check" item below.

The user will lead the full restructure later ("for now do something we will worry about that
later"). Until then: an interim pass in this direction only. `dev/docs/latex-v2/` on
`wt/latex-v3` is the user's own draft with the same split (dynamics / models / analysis): use it
as the reference for order and style, do not edit it.

## TODO (added 2026-12-19, user request) — reference frames: ECI + launch-site NED

Written from `dev/docs/architecture-eci-frames.md` sections 3 to 6 into `systems/frames.tex`. If the
design changes when it is approved, that section has to follow.

- [x] Frame definitions and transforms: ECI (definition), NED0 (integration; launch site at
  ignition, frozen in ECI), NED(t) (launch site now, rotating with Earth). Flat Earth is the
  non-rotating, constant-gravity case.
- [x] Equations of motion without Coriolis/centrifugal terms; initial velocity
  `Omega x r_0`; air-relative velocity `v - Omega x r - wind` for drag and pointing.
- [x] `systems/noninertial.tex`: superseded, file deleted.
- [x] `models/gravity.tex`: ECI needs pure gravitation; 9.80665 already includes the centrifugal
  part. Table of allowed combinations added.
- [x] The rail is Earth-fixed, so it moves in ECI during launch (`systems/frames.tex`, "What the rail
  needs"; `systems/rail.tex` points there).

## TODO (added 2026-12-19, user request) — projection from 3D to 2D

Purpose: a later 2D point-mass controller fed by 3D states. Nothing here is coded. Written into
`analysis/projection.tex`.

- [x] **States.** Project onto the vertical plane containing the current velocity, from
  launch-site NED: `V_h = sqrt(v_N^2 + v_E^2)`, `V = sqrt(V_h^2 + v_up^2)`,
  `theta = atan2(v_up, V_h)`, `psi = atan2(v_E, v_N)`. `V`, `theta`, `h` are exact; heading is
  dropped. State why the launch plane is not used (it loses crossrange speed), and that `psi` is
  undefined in vertical flight.
- [x] **Incidence.** With air-relative body velocity `(u, v, w)`: total angle of attack
  `alpha_t = atan2(sqrt(v^2 + w^2), u)`, flow roll angle `phi = atan2(v, w)`. Relate both to the
  existing `alpha_z`, `alpha_y` (`models/aerodynamics.tex`).
- [x] **Coefficients, 2D to 3D.** `C_X(M, alpha_t)`, `C_Z = C_N cos(phi)`, `C_Y = C_N sin(phi)`;
  roll moment zero. Yaw sign derived and checked numerically: `C_m = C_m2D cos(phi)`,
  `C_n = -C_m2D sin(phi)`. Inverse: `C_N = sqrt(C_Y^2 + C_Z^2)`.
- [x] **Validity.** Three or more identical, evenly spaced fins at small incidence. Not valid for
  large incidence, canted fins or asymmetric parts (e.g. a single air brake).
- [x] **Drag seen by a zero-incidence point mass.** `C_D = C_X cos(alpha_t) + C_N sin(alpha_t)`;
  neglecting the second term underestimates drag and overpredicts apogee. Use air-relative, not
  ground, velocity.

## `sec:systems-flight:forces` (now systems/forces.tex, "Forces and moments")

**All three closed 2026-12-19.** #1: the equation is kept as the user wanted; `M_aero` is now defined
as only the part the fixed point does not cover (damping, roll drive, moving centre of pressure), and
`C_m = -SM C_Z` is stated as the arm term in the analysis. #2: table at the top of the section. #3:
`r_t`, `r_m`, `r_p` have nomenclature entries; `x_cm` became `x_m`, propellant station `x_p` became
`x_prop` so it no longer collides with `r_p`. Other entries below that mention `x_p`, `x_cm` or the
missing definition of `R(q)` (now in `appendix/conventions.tex`) are closed too.

- **Deferred #1 — possible aero-moment double count.** The new equation decomposes the
  aerodynamic moment as `(r_p - r_m) x F_aero + M_aero`, but `models/aerodynamics.tex`'s
  `C_{m_alpha} = -C_{Z_alpha} * SM` (linearized subsubsection,
  `\label{model:aerodynamics:linearized}`) already encodes that same lever-arm contribution
  inside `M_aero`. Flagged by the reviewer 2026-12-08; user said keep as-is for now
  ("it's valid"). Revisit at the final principles pass.
- **Deferred #2 — lost symbol-to-model mapping.** The old per-force itemised list
  (symbol -> point of application -> citation to the model section supplying it, one per
  force/moment) was replaced by a short prose sentence that drops the per-symbol model
  citations. Decide at the final pass whether that symbol <-> model-section mapping needs
  to live somewhere.
- **Deferred #3 — undeclared / inconsistent point symbols.** `\bm{r}_t`, `\bm{r}_m`,
  `\bm{r}_p` (new in this equation) have no `\nomenclature` entries and do not match the
  point names used in `thrust.tex` (`\bm{r}_k` / `\bm{r}_1`, `\bm{r}_{\text{cm}}`) or
  `aerodynamics.tex` (`x_{\text{cp}}`). User said keep the names; nomenclature entries are
  still missing. Revisit at the final pass.

## RESOLVED 2026-12-08 — `tests/test_model_docs.py` is green again (19 passed)

The section below is kept for the record; all three labels are handled.

- `eq:flight:m2` — bare `\notsim{not coded}` added after its equation, plus a **fix to the
  checker itself** (below) so that `\notsim` counts as an exemption at all.
- `eq:flight:newton`, `eq:flight:m1` — `Implements:` docstring lines added in
  `src/rocket_physics/dynamics/translational.py` (ll. 4-5; the old `rhs_point.py` was replaced by
  the vector point-mass model, `eq:flight:m1` by `eq:flight:m1-vector`) by a developer in parallel. Deliberately
  *not* marked `\notsim`: they are coded, and `preamble.tex` forbids a marker that misstates
  implementation status in either direction.
- `eq:flight:m3` — still exempt via its own `\simtodo{}` (differential check).

### Checker gap fixed: `\notsim` now exempts a label (affects every future section)

`tools/check_model_docs.py`'s `_SIMTODO_RE` matched only the literal `\simtodo{`, so a `\notsim{}`
marker — the one that states plainly "not in the simulator" — did not satisfy assertion 2 at all.
That made the marker the pass is standardising on useless as an exemption, and pushed sections
towards a `\simtodo` they do not mean. Changed:

- added `_NOTSIM_RE = re.compile(r"\\notsim\{")` beside `_SIMTODO_RE`;
- factored the label-span scan into `_eq_labels_marked_by(docs_root, marker)`, so both markers use
  one definition of what a label "owns";
- `simtodo_marked_eq_labels()` kept (name and behaviour unchanged — `tests/test_model_docs.py`
  imports it and asserts on it directly), plus new siblings `notsim_marked_eq_labels()` and
  `exempt_eq_labels()` (the union);
- `check_model_docs()` now subtracts `exempt_eq_labels()` instead of `simtodo_marked_eq_labels()`.

Assertions 1 and 3 untouched; `\simtodo` and `Implements:` matching untouched.

**Note, not a defect to fix:** `python tools/check_model_docs.py` still executes nothing — the
module has no `__main__` block and is imported by `tests/test_model_docs.py`, which is the gate.
Adding one was judged out of scope. Use `uv run pytest tests/test_model_docs.py`; `CLAUDE.md`'s
"обязателен также `tests/test_model_docs.py`" already says so.

## (historical) BLOCKING — `tests/test_model_docs.py` fails

`python tools/check_model_docs.py` has **no `__main__` block**: run as a script it always
exits 0 with no output and checks nothing. The real gate is
`uv run pytest tests/test_model_docs.py` (blocking per `CLAUDE.md`). It currently fails:

```
undocumented_eq_labels=('eq:flight:m1', 'eq:flight:m2', 'eq:flight:newton')
```

Cause: the checker is text-level and does not skip LaTeX comments. While those equations were
commented out, each label's span happened to contain a `\simtodo{`, so assertion 2 ("every
`eq:*` label is either `\simtodo`-marked or cited by an `Implements:` docstring line in
`src/`") was satisfied. Un-commenting them as live equations and deleting the dead marker
blocks removed the markers, so the three labels are now unmarked and uncited.
`eq:flight:m3` is unaffected — its new `\simtodo{}` (differential check) marks it.

Not fixed here: every available fix is a decision the user has not made. Options:

1. Add `Implements: eq:flight:newton` / `Implements: eq:flight:m1` docstring lines in
   `src/rocket_physics/dynamics/translational.py` (then `rhs_point.py`, since deleted; it cited §5.4.1 of the architecture spec, not
   the equations). This is the fix the deleted M1 comment itself called "one line in
   `rhs_point.py`" (now `translational.py`), and it is accurate: M1 and the translational law *are* what every run
   integrates. Leaves `eq:flight:m2` still failing (genuinely not coded) — needs option 2 or 3
   for that one.
2. Re-add a `\notsim{}`/`\simtodo{}` marker to M2 (and to `newton`/`m1`), which is what the
   deleted blocks did. Correct for M2 by the `preamble.tex` convention; wrong-flavoured for
   `newton`/`m1`, which are coded, and it puts prose back that this pass just removed.
3. Drop the labels from the live equations and keep plain `equation*`/`align*`. Not possible
   for `eq:flight:newton` (four live `\eqref` call sites) or `eq:flight:m2` (cited by the new
   M3 `\simtodo`); possible for `eq:flight:m1`, nothing cites it.

Recommendation: option 1 for `newton` + `m1` (a code-side change, so a separate developer
ticket, not this prose pass), option 2 for `m2` only.

## `sec:systems-flight:m1` / `m2` (approved edits applied 2026-12-08)

- New unit-vector convention `\hat{\bm{e}}_{rx/ry/rz}` (rocket frame) and
  `\hat{\bm{e}}_{gx/gy/gz}` (ground frame) is now used in `flight.tex`, with `[D]`
  nomenclature entries for `e_rx` and `e_ry`. It **overlaps the existing
  `\hat{\bm{b}}_x`/`\hat{\bm{b}}_*` body-axis convention** used in
  `appendix/conventions.tex`, `models/mass.tex` and `models/aerodynamics.tex` (which has no
  nomenclature entry of its own). Cross-file reconciliation — pick one convention, declare it
  in `sec:appendix:notation`/`sec:appendix:conventions`, and sweep the other out — is deferred
  to the final pass. Nothing outside `flight.tex` was touched.
- Scalar `q` (pitch rate, M2) and `\bm{q}` (attitude quaternion, M3) are both live in the same
  subsection. Both have nomenclature entries, so it is legible, but it is a near-collision
  worth a look at the final pass.
- `\vartheta`: a proposal to drop its nomenclature entry as orphaned was **withdrawn** — it is
  not orphaned. `models/aerodynamics.tex` (~l. 342-358, ~427-428) defines
  `\alpha_z = \vartheta - \chi` and cites `\vartheta` as "the pitch attitude" without
  re-defining it. The entry is kept and one sentence was added to M2 restoring `\vartheta` as
  the independent attitude state with closure `d\vartheta/dt = q`. Correctness fix, applied
  without a separate user confirmation.

## `sec:systems-flight:m3` (6-DOF) — FIRST DRAFT, not an approved edit

Content is new synthesis by the architect from the old commented-out M3 text, not a dictated
edit. It needs the user's review before it counts as settled. Open judgment calls, all left
undecided in the draft:

- ~~**Behavioural paragraph placement.**~~ **RESOLVED 2026-12-08** (user: move it). Moved out of
  `flight.tex` into `analysis/analysis.tex` § `sec:analysis:roll` ("Roll equilibrium and off-axis
  weathercocking"), which already held the crosswind/weathercocking mechanism — so only what
  *follows* from it moved (lateral drift → landing dispersion; roll–pitch resonance, tied to
  `\eqref{eq:flight:m3}`'s gyroscopic term and to `\omega_n` of `sec:analysis:stability`). No new
  subsection: duplicating weathercocking would have been the only reason for one. Uncommented in
  both files; `flight.tex` keeps a one-sentence pointer in the thrust.tex style ("…what that
  coupling does to a flight is drawn out in \S\ref{sec:analysis:roll}"). The receiving
  subsection's existing `\notsim` already covers the new paragraph.
- **Differential-check `\simtodo{}` kept** (6-DOF constrained to the pitch plane must reproduce
  `\eqref{eq:flight:m2}`). Still open. Side effect to know about: it is the only thing exempting
  `eq:flight:m3` from assertion 2 — drop it and `m3` needs a `\notsim{}` instead (now a valid
  exemption, see the checker fix above) or the gate goes red.
- **M3's own marker prose** is still long (`\notsim{not coded: it needs the full inertia
  tensor... }`, `\simtodo{...}`), while M2 now carries a bare `\notsim{not coded}` per the user's
  "no prose inside markers" call. Not trimmed unilaterally — M3's text carries real information
  (which two models are missing). Say whether the bare form applies report-wide.
- **Quaternion component order and rotation sense** are not invented here; the draft cites
  `\S\ref{sec:appendix:conventions}` as the old text did. That section still has to define them.
- **State layout** is a bare parenthetical `(\bm r(3), \bm v(3), \bm q(4), \bm\omega(3), m)`.
  The old "M3 is a strict superset of M2..." framing and the "state layouts are descriptors,
  metrics use named accessors" note are dropped, matching how M1/M2 no longer narrate what is
  new relative to the previous model. Confirm that is wanted.
- ~~`\bm{R}(\bm{q})` and the body-frame superscript `b` are not in the draft.~~
  **RESOLVED 2026-12-08** (user: restore them, with the reason). Restored in the old shape:
  thrust and aero grouped under one `\bm{R}(\bm{q})(\cdot)`, weight outside it, superscript `b`
  on `\bm F^{\,b}_{\text{thrust}}`/`\bm F^{\,b}_{\text{aero}}`, plus one clause giving the user's
  reason — each force is rotated or not according to the frame it is natively defined in (gravity
  is ground-frame already; thrust and aero are rocket-frame by construction).
  - Judgment call made while doing it: `\bm{M}_{\text{aero}}` in the rotational row also got the
    `b` superscript. `appendix/conventions.tex` says "an unmarked vector is in the local ENU
    frame", so leaving that one unmarked in a body-axis equation would have been a false
    statement. The lever arms `\bm{r}_t/\bm{r}_m/\bm{r}_p` are still unmarked — they are covered
    by the prose ("rotation in the rocket frame") and fall under Deferred #3's symbol cleanup
    rather than getting superscripts now.
  - **Later the same round (user: "remove the two explanations R(q)"):** both `\bm{R}(\bm{q})`
    explanations were deleted — the "rocket-to-ground rotation / weight stands outside it"
    paragraph, and the "component order and rotation sense are notation… cites
    `sec:appendix:conventions`" clause. Equations and the superscripts stay; the
    norm-preservation/renormalisation sentence stays (a numerical fact, not an explanation of
    `\bm R`). **Consequence to settle at the final pass:** `\bm{R}(\bm{q})` is now used in
    eq. 2.1.6 and defined nowhere in the report — no prose, no `\nomenclature` entry, and the
    pointer deferring quaternion order/sense to `sec:appendix:conventions` is gone with it.

## Superscript rename `b` → `r` (whole report, 2026-12-08)

The frame superscript was `b` for "body frame"; this pass settled on "rocket frame"
(`\hat{\bm{e}}_{rx/ry/rz}`), so the token was renamed document-wide rather than left mismatched
between M3 and everything else. Mechanical: `^{\,b}` → `^{\,r}`, 12 occurrences in 3 files —
`appendix/conventions.tex` (the definition at ll. 89-90 and the use at l. 119),
`models/aerodynamics.tex` (ll. 31, 79-81, 326), `systems/flight.tex` M3 (ll. 130, 133-134) — plus
the one prose sentence naming it ("Body-frame components carry a superscript $b$
($\bm{F}^{\,b}_{\text{aero}}$)" → "Rocket-frame components carry a superscript $r$
($\bm{F}^{\,r}_{\text{aero}}$)"). Re-grep confirms no `b`-superscript remains
(`models/thrust.tex:118`'s `^{t_b}` is a burn-time integral limit, unrelated). Nothing else in
`conventions.tex`/`aerodynamics.tex` was reviewed or touched — out of scope this round.

**Left for the final pass — the word "body" in prose and nomenclature still lags the token:**

- `flight.tex` nomenclature: `$\bm{q}$, $\bm{\omega}$` reads "Attitude quaternion (body to ENU)
  and body angular velocity"; `$p$` reads "the body-axis component of $\bm{\omega}$".
- `conventions.tex` l. 120: "it takes body-frame position vectors".
- The remaining "body frame" / "body axis" / `\hat{\bm{b}}_*` prose across `conventions.tex`,
  `mass.tex` and `aerodynamics.tex` — same reconciliation already logged for `\hat{\bm{b}}_*`.

## `model:mass` (mass.tex, 2026-12-08) — restored and renamed, symbol mismatch closed

Resolves the Deferred #3 symbol-mismatch item above for `\bm{r}_m`: the user renamed this
file's own CoM symbol from `x_{\text{cm}}`/`\bm{r}_{\text{cm}}` to `x_m`/`\bm{r}_m`, matching
what `flight.tex`'s force-assembly equation already used. Nomenclature renamed to match
throughout.

CoM is now explicitly general (`\bm{r}_m = -x_m\hat{\bm{e}}_{rx} - y_m\hat{\bm{e}}_{ry} -
z_m\hat{\bm{e}}_{rz}`), carrying constant radial misalignment `y_m, z_m` -- user's deliberate
choice over dropping them. Its stability consequence is a new backlog stub,
`sec:backlog:com-misalignment`, deferred until static-margin/stability analysis is ready for it
-- not analysed yet, just anchored.

**Equation-labelling granularity fixed to match `flight.tex`'s precedent** (one label per
headline result, not one per algebra step) after a real gate failure: the architect's first pass
gave 11 separate `eq:mass:*` labels (one per intermediate step) and 8 of them failed
`tests/test_model_docs.py` as "undocumented," because `tools/check_model_docs.py`'s label-span
rule -- a label's span ends at the *next* `\label{}` of ANY kind, including another `eq:*` label
-- is a **deliberately tested invariant**
(`test_simtodo_marked_eq_labels_does_not_leak_across_the_next_label`), not a bug to widen.
Checker left untouched. Fixed in `mass.tex` instead: cut to 4 labels total
(`eq:mass:prop`, `eq:mass:com-rate`, `eq:mass:inertia-yy`, `eq:mass:inertia-tensor`), each a
genuine "the model computes this" claim; every intermediate step (the three CoM averaging forms,
the inertia offset relations, the excursion formula) stays a plain numbered equation with no
label -- satisfies the user's numbering request without tripping the checker.

`eq:mass:prop` (propellant depletion closed form) turned out to be genuinely coded
(`src/rocket_physics/models/mass/linear_burn.py`'s `flow_rate(t)`) -- given a real
`Implements: eq:mass:prop` docstring citation there instead of a `\notsim` exemption, which
would have misstated its status. The other three labels are `\notsim`-exempt (restored/placed
within their own label's span, after the fix above). `tests/test_model_docs.py`: 19 passed.

**Still open, left for the final pass:** whether to sweep `gravity.tex`/`flight.tex`/`rail.tex`/
`parachute.tex`'s remaining `equation*`/`align*` environments to numbered form too -- the user's
"majority of equations don't have reference numbers" complaint was raised for `gravity.tex`
specifically and acted on file-by-file so far (`mass.tex` now fully numbered), not swept
report-wide.

## RESOLVED 2026-12-08 — ground frame renamed ENU -> NED (report only, not code)

User decision: switch the whole report's declared ground frame from ENU to NED. Scoped to
"report only, for now" when asked -- the actual simulator code (`frames.py` etc.) is **not**
touched and stays whatever it currently is; a code-side switch, if wanted, is a separate
developer/architect task, not part of this LaTeX pass.

Checked first that this is cheap: the ENU frame was never formally derived in
`conventions.tex` -- only named, with its actual derivation still owed by the frame's own
`\restodo{}`. No equation anywhere in the report uses `z` numerically (grepped); only the
nomenclature entries name the frame. So this was a label swap, not an undo of worked physics.
Five spots, two files:

- `conventions.tex`: the `\restodo{}` naming the frame ("east--north--up" -> "north--east--down");
  the `\ai{}` convention line ("local ENU frame" -> "local NED frame").
- `flight.tex` nomenclature: `$\bm v$` ("ENU frame" -> "NED frame"); `$x,y,z$` (z's meaning flips
  -- reworded to "down coordinate... altitude is $-z$", was "altitude coordinate"); `$\bm q,
  \bm\omega$` ("body to ENU" -> "rocket to NED", and "body angular velocity" -> "rocket angular
  velocity" -- **closes one of the four "body" wording residuals** logged under the b->r
  superscript rename above; three remain there).

M1's gravity-turn kinematics (`eq:flight:m1`) needed no sign change -- $\theta$ is measured from
local horizontal, frame-independent of the ENU/NED choice.

## `model:gravity` (gravity.tex, 2026-12-08)

Removed a stray CoM definition (`\bm{r}_m = -x_m\bm{e}_{rx} - y_m\bm{e}_{rz} - z_m\bm{e}_{rz}`,
with a bug -- both the y and z terms used `\bm{e}_{rz}`) that duplicated and conflicted with
`model:mass:cm`'s own `\bm{r}_{\text{cm}}(t) = -x_{\text{cm}}(t)\hat{\bm{b}}_x` (different symbol
name, on-axis only vs. this one's off-axis misalignment, no derivation). User's call: delete and
point to `\S\ref{model:mass}` instead of fixing in place -- gravity.tex only needs "weight acts at
the CoM", not a definition of where the CoM is. Also fixed on the way: `center`/`atomspheric`
typos. **Narrows Deferred #3 above**, but doesn't close it: `flight.tex`'s bare `\bm{r}_m` still
has no nomenclature entry and still doesn't match `mass.tex`'s `\bm{r}_{\text{cm}}` by name --
reconcile at the final pass.

Also fixed in the same file, same day: the Flat-Earth direction equation
(`\hat{\bm{g}} = \hat{\bm{e}}_{gz}`) had a stale sentence right after it naming a symbol
(`\hat{\bm{e}}_{\text{up}}`) no longer in the equation -- reworded to name `\hat{\bm{e}}_{gz}`
instead, and now reads correctly now that the ground frame is NED (down-positive, so no sign
flip is needed, see the ENU->NED entry above). The "Numerical field" subsubsection was rewritten
per the user's own `\todo{}`: states the two kinds directly (scalar-potential-grid /
magnitude-only vs. full-vector-field) instead of justifying why the subsubsection sits outside
the magnitude/direction lists above; todo removed as resolved.

## Notation (whole report)

- ~~`\dot{\bm\omega}` vs Leibniz derivatives.~~ **RESOLVED 2026-12-08** (user caught it).
  `appendix/conventions.tex` ll. 90-91 states the rule: upright `\mathrm{d}` for derivatives, the
  overdot reserved for `\dot m`. `\dot{\bm\omega}` was the only term in the report breaking it;
  now `\dfrac{\mathrm{d}\bm{\omega}}{\mathrm{d}t}` in both places it appeared —
  `sec:systems-flight:forces` (eq. 2.1.1) and M3 (eq. 2.1.6). `\dot m` untouched everywhere;
  M2's `\mathrm{d}q/\mathrm{d}t` was already correct.
- Note for the final pass: that rule still lives inside an `\ai{}` (proposed-not-reviewed) block
  in `conventions.tex`. It now has report-wide conformance, so it is a candidate for promotion out
  of `\ai{}`.
