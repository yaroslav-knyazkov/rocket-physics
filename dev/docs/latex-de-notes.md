# LaTeX rework for the DOF/EKF stage: change log

Scope: integrate the merged planar 3DOF, 6DOF, 6DOF-to-planar reduction, sensor error models, IMU-at-offset truth,
and error-state EKF into the user's LaTeX draft (`dev/docs/latex/`), using the equation fragments in
`dev/docs/latex-pending/de-*.tex` and the architecture doc (`dev/docs/architecture-dof-ekf.md`, §4, §6-§8, §15).
Labels from the fragments are kept verbatim. Unverified literature (architecture §18, "from memory") is marked
with `\restodo{}` and not cited as verified. No Bash here: the document has not been compiled.

## Decisions taken while writing (for the user's review)

- Where a user statement contradicts the code, the implemented method replaces it and a `\simtodo{...}` note says
  what changed. Examples: noise density rule (sigma = N/sqrt(dt), not d sqrt(f/2)); flow angles (beta = asin, plus
  alpha_t, not alpha_y = atan2); 3DOF and 6DOF "not coded" markers removed; drift now modelled.
- Symbols: the misalignment matrix of the sensor model is written with `\bm{\Delta}` and the scale-factor matrix with
  `\bm{S}`, because a bare `M` is a moment in the notation rule (appendix/conventions.tex, rule 2 and the Mach note).
- The D5 decision (OpenRocket axial-drag correction at incidence, default) is recorded as a `\simtodo`: the
  fragment says C_A = C_D0 until the correction is sourced, so the code presumably does not have it yet.
- The reduction section (R3, air-relative plane) is added to analysis/projection.tex as a subsection, with the
  reduction study results summarised there.
- Labels already present in the user's draft and listed in `PENDING_DOC_LABELS` (tests/test_model_docs.py) are
  kept as they are: see the risk note at the end.

## Per-file log

- **systems/flight.tex.** Added: the point-mass "axial forces only" rule (eq. flight:point-mass-aero, the limit of
  aero:axial at alpha_t = 0); the zero-roll attitude for the sensors (eq. flight:zero-roll-frame, flight:zero-roll-rate);
  "How the code runs it" for the planar model (eq. flight:planar-constraint, I_yy omega_y' = M_y) and the step-size
  rule (omega_n, 0.3 refused, 2.8 limit); the rigid-body loads (eq. flight:rigid-loads, with the F^r superscripts and
  F_axial/F_normal/M_normal/M_damp/M_roll/M_jet as named in the notation rule); a paragraph on the canopy switch.
  Changed: removed `\notsim{not coded}` on the 3DOF and the 6DOF (both are coded now). Simtodo on the attitude after
  canopy opening: the planar fragment says held, architecture §5.3 says zero-roll frame; the text follows §5.3.
- **systems/forces.tex.** Changed: the angle-of-attack paragraph. alpha_y = atan2(v,u) replaced by the sideslip
  beta = arcsin(v/|v_rel|), plus alpha_t and phi (eq. aero:flow-angles). Added: the axial and normal split
  (eq. aero:axial, aero:normal-force, aero:normal-moment) and the simtodo on D5 (no axial correction yet). Changed:
  rotational equation paragraph, jet damping is now included (simtodo). Nomenclature updated for beta, alpha_t, phi,
  C_A, C_Nalpha.
- **systems/rail.tex.** Added: "Rigid bodies on the rail" (eq. rail:attitude, continuity at rail exit, tip-off still
  not modelled).
- **models/thrust.tex.** Changed: removed `\notsim{not coded: thrust always acts along the velocity}`; the point
  mass still has no tilt, the planar and 6DOF thrust line is coded. Added: eq. thrust:misalignment (the symbol is
  e_T, not x_t, because x_t is the thrust station in the user's text; the nozzle station is x_n) and eq. flight:jet-damping
  (dot m, not dot m_f, to follow the notation). Grain subsection: removed `\notsim{not coded}`, added the two sources
  of propellant inertia (explicit at ignition, or grain geometry), eq. mass:grain-inertia for the core burner, and
  `\notsim` for the end and whole-surface burners.

- **models/mass.tex.** Changed: the centre-of-mass `\notsim` replaced by the coded flight form (eq. mass:cg-of-mass,
  m_prop = clip(m - m_s, 0, m_prop0)); the pitch-inertia `\notsim` replaced by a note that the tensor's pitch
  component is the same expression; the tensor `\notsim` replaced by the code's form (eq. mass:inertia-of-mass, with
  d = -(x_prop - x_s) e_rx; the sign does not matter for dd^T). Notation: m_s and x_s kept from the draft; the
  fragment's m_dry and x_dry are the same quantities. Nomenclature added for I_prop0.
- **models/aerodynamics.tex.** Changed: the "lift only below Mach 1" limit bullet (D4: build-up to Mach 3, error
  beyond the data, user table overrides). Added: supersonic fin slope paragraph (eq. aero:fin-cna-supersonic), with the
  Mach 1-1.5 linear bridge marked as a project choice (restodo). Changed: remaining-moment equation now carries the
  coded damping and roll forms (eq. aero:damping, aero:roll); the roll term is a constant C_l0 (simtodo: the draft
  had a cant-angle term); its `\notsim` restated (coefficients are inputs). Opening sentence: alpha_y replaced by
  alpha_z, beta, alpha_t. Nomenclature: C_l0 replaces C_l-delta.
- **models/sensors.tex.** Changed: noise density rule (sigma_w = N/sqrt(dt), eq. sensors:white-noise, with the
  sqrt(2) difference to the draft as simtodo); drift sentence (now modelled, simtodo; the backlog entry is left
  for the user); the "none of these is modelled" sentence for range (now clipped); the barometer "not in the model"
  sentence (port table now in, simtodo); the gyroscope `\notsim` (now coded, simtodo). Added: "Full error model of
  an inertial sensor" subsection (eq. sensors:scale-misalignment, sensors:inertial, sensors:gauss-markov; a
  `\notsim` written first was removed because inertial.py does code the scale factor and misalignment); the
  IMU-at-offset truth (eq. sensors:imu-truth, sensors:kinematic-alpha, with a simtodo); the barometer port and lag
  (eq. sensors:baro); GPS receiver (eq. sensors:gps); magnetometer (eq. sensors:mag; dip and declination written as
  I_dip and D_dec because the fragment's I is also the identity). Derivatives written as d/dt, not overdots. The
  misalignment matrix is Delta and the scale-factor matrix S (a bare M is a moment in the notation rule).
- **control/estimation.tex.** Added, after the existing "When the filter is wrong" subsection, a new subsection
  "Error-state extended Kalman filter" (label sec:control:ekf) with subsubsections: states and error states,
  prediction (eq. estimation:ekf-predict, ekf-error), process noise (eq. estimation:ekf-q,
  ekf-noise-from-specs), updates and gating (the measurement list, eq. estimation:gate, ekf-update; restodo on the
  reset convention), pad alignment (eq. estimation:triad; restodo on TRIAD), zero-velocity updates and liftoff (eq.
  estimation:liftoff as the absolute override, eq. estimation:liftoff-relative as the default; simtodo on the change),
  delayed GPS fixes (eq. estimation:gps-replay; label sec:control:estimation:gps-delay used by the sensors page), and
  what the consistency study found (NEES/NIS table from the study, the two findings fixed, the limits). The existing
  vertical filter is untouched.
- **analysis/projection.tex.** Top `\notsim` narrowed to the conversions. Added subsubsection "Reducing a
  six-degree-of-freedom state to the plane" (label sec:analysis:projection:reduction): the question, the three facts,
  the air-relative plane (eq. projection:air-plane), attitude and rate (eq. projection:attitude), the reported
  diagnostics and eps_D bound, the other planes, wind from attitude, and the study results as Table
  tab:projection:reduction (5 m/s crosswind) with the other key numbers in text. Simtodo on the wind-altitude
  convention found by the study. Nomenclature for beta_drop, eps_D, w.
- **numerical/states.tex.** The 3DOF row replaced by the planar 14-number layout (decision D1); the `\notsim`
  replaced by the coded status; simtodo.
- **appendix/conventions.tex.** The alpha_y bullet replaced by the sideslip beta; the sign is flagged as unchecked.
- **appendix/model-inventory.tex.** Rows for planar 3DOF/6DOF, centre of mass and moment of inertia changed to coded
  and run (taken from the architecture, not re-checked row by row; simtodo above the table).
- **systems/flight.tex, forces.tex, rail.tex, thrust.tex: notation.** Derivatives written as d/dt (overdots removed),
  the identity written as 1, thrust direction as e_T (x_t is the thrust station in the draft).

## Not changed on purpose, and risks for the orchestrator

1. **Labels in PENDING_DOC_LABELS that the draft already has.** `tests/test_model_docs.py::test_pending_doc_labels_are_still_missing_from_the_latex`
   asserts that no PENDING_DOC_LABELS label is present in the LaTeX. The draft already has `eq:estimation:predict` and
   `eq:estimation:update` (vertical filter, control/estimation.tex), and `eq:sensors:reading`,
   `eq:sensors:specific-force`, `eq:sensors:baro-height`, `eq:sensors:baro-error` (models/sensors.tex). These are the
   user's own labels and were kept. The pending list in main must be reconciled with the draft before that test can
   pass against it.
2. **Backlog is stale (not edited: backlog/ is outside the scope given).** backlog/backlog.tex still says the 3DOF and
   6DOF models are needed first (about lines 31, 141, 348), sensor drift and scale factor are missing (about 151, 157),
   and the supersonic fin equations (3.41)-(3.49) are missing (about 344). The user should update them.
3. **Noise-density rule.** The draft's rule sigma = d sqrt(f_s/2) and the code's N/sqrt(dt) differ by sqrt(2). The
   code's rule is used and flagged. Which one matches the datasheets is a user decision.
4. **Sign of beta.** Not checked against the code. The conventions appendix says so.
5. **Attitude of the point mass after canopy opening.** The planar note (DE-A4) says held; the architecture (§5.3) says
   it follows the zero-roll frame. The text follows §5.3 and flags it.
6. **Axial drag at incidence (D5).** The fragment says C_A = C_D0 until sourced; decision D5 says OpenRocket's
   correction by default. Written as C_D0 with a simtodo.
7. **Literature.** Nothing from architecture §18 is cited as verified. TRIAD, the ESKF reset convention and the
   Mach 1-1.5 bridge carry `\restodo`. The study numbers come from the two study files in main; the test rocket is
   invented and the text says so.
8. **Wind-altitude convention in reduce().** RESOLVED in code (coordinator follow-up): `reduce()` reads the wind at the
   height above the pad, like the other models. The projection text states this; the simtodo was removed.
9. **Coefficient dependence** in aerodynamics ("C(Ma, Re, alpha_y, alpha_z)") still names alpha_y; left as it is
   because it is a different statement (table dependence). Align if the user wants.
10. **Not compiled.** No Bash. Checked: every changed file has equal `\begin`/`\end` counts (338 of each over 28 files),
    the new cross-references point to labels in the draft, and the packages used are those already loaded (amsmath,
    bm, xcolor and the macros of preamble.tex, graphicx). No new package is needed.

## Follow-up (coordinator)

- **analysis/projection.tex.** The wind-altitude simtodo removed; the text states the implemented behaviour (wind read at
  the height above the pad, as in simulations/reduction.py).
- **backlog/backlog.tex.** Marked implemented, with \ref to the new sections: the 3DOF/6DOF flights (sec:systems-flight:m2,
  m3; the reaction-wheel and loop items keep their own status), the gyroscope (model:sensors:gyroscope,
  model:sensors:inertial), the attitude-based filter (sec:control:ekf; the loop still runs the vertical filter), the
  sensor scale factor, misalignment, drift and range (model:sensors:inertial; vibration and bandwidth still open), and
  the 3DOF prerequisite of the drag factor. The supersonic fin item (around line 344) is kept open, with the note that
  the fin slope (3.41) is coded and K1 to K3 and the fin centre-of-pressure shift are being worked on. Not edited:
  "Vector equations" items (still accurate as a list of what the flight shares).

## Status

All fragments listed in the task are integrated, with their labels kept verbatim. Not compiled.

## 2026-12-26: angle-of-attack model (DE-A2/A3/A5) and EKF fixes (ekf-tune)

Sources read: `alpha-drag/dev/docs/latex-pending/de-a5.tex` (new), updated `de-a2.tex`, `de-a3.tex`;
`alpha-drag/dev/docs/architecture-alpha-drag.md` §5-§8 (Grep-anchored); `main/dev/docs/latex-pending/ekf-tune.tex`;
`main/dev/docs/ekf-consistency-study.md` (N = 100 run of record).

### Per-file log

- **models/aerodynamics.tex.** Limit bullets updated: "zero angle of attack" now points to the new model; "lift above
  Mach 1" now states the transonic/supersonic range (0.9 up to Mach 3); the "not included in the lift" bullet became
  "included now" (Galejs lift, sin(alpha)/alpha as sin alpha, fin CP with Mach). The old supersonic-fin paragraph
  (eq:aero:fin-cna-supersonic, 2/beta form, linear bridge) is replaced by a pointer; its label now lives once, in the
  new subsubsection. New subsubsection `model:aerodynamics:incidence` (before the coefficient tables) with: sources
  paragraph; wind-axis drag from C_A and C_N (no label); the axial multiplier (eq:aero:axial-multiplier, C_X0 used
  for C_D0); body lift (eq:aero:body-lift); the normal force at angle with the fin stall and the centre of pressure
  (eq:aero:normal-force-alpha); Busemann coefficients (eq:aero:busemann); the transonic quartic
  (eq:aero:fin-cna-transonic); the fin centre of pressure with Mach (eq:aero:fin-cp-mach, with G and the quintic Q);
  user tables at an angle; nomenclature. Backlog-style items in the simtodo: the linear bridge is gone.
- **systems/forces.tex.** eq:aero:normal-force now uses C_N(Ma, alpha_t) (was C_Nalpha(Ma) alpha_t); eq:aero:normal-moment
  uses x_cp(Ma, alpha_t). The paragraph after the normal force states the nonlinear coefficient and C_D = C_A cos + C_N
  sin. The "C_A = C_X0, D5 not included" simtodo is replaced by a simtodo stating what changed. Nomenclature for C_A, C_N.
- **backlog/backlog.tex.** The supersonic-fin item is marked implemented (with the open remainder: comparison with
  OpenRocket output on a reference rocket). The fin-CP-move and the angle-of-attack items are marked implemented too,
  with the table of C_A still open. Not a rewrite of the backlog structure.
- **control/estimation.tex.** States: barometer bias in the state by default when a barometer is fitted (16 error
  states, 15 without); intro sentence changed from "optionally". Prediction: eq:estimation:ekf-predict uses R_mid; new
  paragraph "Midpoint attitude" with eq:estimation:midpoint-strapdown and the three transition-matrix terms (unlabelled).
  Pad alignment: the diagonal covariance replaced by eq:estimation:pad-covariance (correlated tilt and bias block,
  body frame). New subsubsection `sec:control:ekf:tuning` with one table (tab:control:ekf:tuning, before -> after,
  N = 100, band 0.846-1.166) and the three fixed defects and limits.

### Decisions taken (for the user's review)

1. **Renamed symbols** (the fragments clash with the draft's notation): the apogee guard mu is chi (mu is the viscosity
   in the Reynolds number); the Galejs constant K is K_G (K_1 to K_3 are Busemann); the fin CP fraction p(Ma) is xi
   (p is the roll rate); the fragment's F(x) is G (F is a force); the aspect ratio A is AR (A is an area); the axial
   multiplier f is f_ax; X_t of the fragment is x_sw (the draft's sweep distance); C_D0 is C_X0 (the draft's name);
   C_Nalpha of the fin and body slopes is C_Zalpha (the Barrowman name of the draft).
2. **Fin-set slope** is written as (C_Zalpha)_1 (n_f/2) k_ff K_T, following the architecture (S_F = (C_Na)_1 (N/2) I(N) K_T).
3. **Pad covariance**: the heading term now holds only the declination (or roll) prior, because the magnetometer noise
   enters through J_m. Simtodo in the text.
4. **Barometer bias default**: stated as "in the state when a barometer is fitted" (the study's default).
5. **Study table**: one table, before -> after per phase, planar and 6DOF (they agree). The study text keeps the
   velocity-burn value 0.74 below the band as conservative.

### Restodo (unverified, for the user)

- Citation: the draft cites "Niskanen, OpenRocket Technical Documentation" and the thesis as two titles. The
  architecture treats them as one document (Niskanen 2009, techdoc.pdf). The text now cites the thesis title with the
  year; confirm that it is the same document and state the OpenRocket release read (the draft has no version).
- The draft has no bibliography file (the backlog says "sources are written out in the text"), so no bib entry was
  added. The full reference is written in the new subsubsection.
- The aspect ratio AR = 2 s^2 / A_fin is the fragment's; check the factor 2 against thesis (3.35).
- K_T in the supersonic range: the architecture writes K_T(B), the draft's K_T has no Mach number. Check.
- The derivative P'(1.5) uses the K1 term alone; the architecture says this is OpenRocket's choice (FSC:617), so it
  is written as implemented, not as a restodo.

### Simtodo (contradicts the earlier draft text, for the user)

- Axial coefficient C_X0 at every angle and linear normal force (forces.tex); the D5 note removed.
- Supersonic fin bridge: linear 1-1.5 (aerodynamics.tex) -> quartic 0.9-1.5; supersonic fin up to Mach 3.
- Pad covariance diagonal, and the magnetometer term in the heading (estimation.tex).
- Midpoint attitude in the strapdown step (estimation.tex).
- Barometer bias optional -> default when fitted (estimation.tex).
- The earlier study paragraph reports 6 flights per case; the N = 100 run is in its own subsubsection.

### Not compiled

No Bash. Checked: `\begin`/`\end` balance in aerodynamics.tex (62/62), estimation.tex (35/35), forces.tex (40 lines,
balanced by edit); every new `\eqref`/`\ref` target is a label in the draft or in this change (eq:aero:fin-cna,
eq:aero:cna-sum, eq:aero:cna-component, eq:aero:cp-component, eq:aero:fin-cp, eq:aero:axial, eq:aero:normal-force,
eq:aero:normal-moment, model:aerodynamics:buildup, model:aerodynamics:coefficients, sec:systems-flight:forces,
sec:backlog:aero-tables); each new label occurs once. No new package (amsmath, bm, nomenclature, table are loaded).
