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
