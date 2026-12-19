# Backlog

Ideas and to-dos that are not planned into a stage yet. LaTeX writing to-dos live in
`dev/docs/latex/rewrite-pending.md`.

## Implement what the report already describes (added 2026-12-19, user request)

**Goal (user).** Code as much of the LaTeX report as possible. The report will be restructured
later; code that no longer matches it is then replaced. Keep the code organized and readable.

**How to work**
- One topic per branch step, tests first, QA before the next one builds on it.
- Plain, readable code: one idea per function, names from the report, short comments that say why.
- A model counts as done only when a run can select it, not when a file exists.
- If the context fills up or the code quality drops: stop and ask the user to compact.

Status comes from the audit on `wt/model-audit` (2026-12-09) and the stage 4 branch. Check each
item against the code before starting it.

### A. Main line, in this order

1. Vertical descent fix (90 degree launch), together with the rail phase.
2. Air density at the rocket's altitude (EF-1); let a run select the ISA atmosphere and the
   measured sounding, which exist but are not registered.
3. Stage 4 aerodynamics: RP-028, RP-030, RP-031, RP-033.
4. Vector form of the point mass, `m a = sum F`, shared 3D core (EF-2 to EF-5).
5. Wind: constant wind, then change with height (EF-6).

### B. Ready to code, no open question

- [ ] Thrust corrected for ambient pressure: coded, not used by any run.
- [ ] Propellant use that follows the thrust curve: coded, not used by any run.
- [ ] Centre of mass over time: on the stage 4 branch, not merged.
- [ ] Moment of inertia over time: pitch value, full tensor, and grain inertia.
- [ ] Static margin history, then the static stability analysis.
- [ ] Gravity that weakens with height, with its matching direction; then the J2 correction.
- [ ] Stop at the ground, and the basic descent events (apogee, impact).
- [ ] Simplified parachute descent, with a given drag coefficient and area.
- [ ] Rail friction and reaction force ("Expanded" in the rail section).
- [ ] Small leftovers of the descent work (`qa-report-descent.md`, round 2):
  - D6: a horizontal rail (`rail_elevation = 0`) is allowed, but the rocket stops at its end.
  - D7: `metrics.impact.impact()` is a poor estimate when a canopy opens just before touch-down or
    the flight has under three samples. `result.landings` is exact.
  - M1: the "too stiff" error can quote an absurd number of pieces.
- [ ] Cut the step at burnout. QA of the descent work found an older, small step error in the ascent
      (apogee about 0.3 ms early at a 0.01 s step). Likely cause, not confirmed: the burn runs on
      past its end within the last step, leaving the mass about 0.4 g too low.

### C. Needs the vector form first

- [ ] 3DOF pitch-plane model: attitude, lift, aerodynamic moment, pitch damping.
- [ ] 6DOF model: quaternion attitude, full inertia, roll.
- [ ] Angles of attack from attitude and wind; thrust misalignment and thrust noise.
- [ ] Earth's rotation and the ECI frame (EF-7 to EF-10; the user postponed this).

### D. Needs a decision or data from the user

- [ ] Wind profile near the ground: which terrain classes, and up to which height.
- [ ] Measured or forecast wind and atmosphere: which data source.
- [ ] Aerodynamic tables over Mach and incidence: which source.
- [ ] Parachute opening and drag data; parachute as a second body.
- [x] Monte Carlo machinery (2026-12-20): `api.run_monte_carlo`, normal / uniform / scale_normal
      dispersion, landing ellipse, failures listed. Still open: the real list of inputs, each with a
      distribution and a source (the demo spreads are placeholders). Also open: an additive spread
      for a list (wind directions now take a factor), a correlated draw (e.g. wind speed and
      direction), and the sensor noise seed per sample is ready but nothing reads it yet.

**Control (user, 2026-12-19).** The two actuators are air brakes and a reaction wheel. Needs a
design before code. The code has only protocols and config fields, the report only placeholders.

- [ ] Control loop in a run: sensors, then filter, then controller, then actuator, at a fixed
      sample rate. The controller sees only the estimate, never the true state.
- [ ] Air brakes: extra drag set by the opening, with a limited opening speed. Works on the point
      mass. Needs the drag of the brakes against opening and Mach.
- [ ] Sensors: barometer and accelerometer first (noise, bias, sample rate, delay), then gyro.
      The gyro needs a model with attitude.
- [ ] Kalman filter: height and vertical speed first; attitude needs 6DOF (extended filter).
- [ ] Reaction wheel: torque, speed limit (saturation) and the `omega x h_wheel` term. Roll needs
      6DOF, pitch needs at least 3DOF. Open question: which axis does the wheel control?

### E. Not planned

- Gridded gravity field (EGM2008): the report itself declines it.
- Space flight, liquid and hybrid propellant: the report only reserves the names.

**Also needed in the report.** Its own to-do section must list everything above that is still open,
plus the existing `\restodo` and `\notsim` markers, so the reader sees in one place what is missing.
The audit found several `\notsim` markers that are out of date (linearized aerodynamics, Barrowman,
speed of sound, humidity).

## Consistent, readable console output (added 2026-12-19, user request)

**Done 2026-12-20.** `presentation/layout.py` defines every section; `FlightInfo(result)` and
`MonteCarloInfo(study)` give `info_*` (print) and `data_*` (dict). Aero history comes from
`api.flight_history`. Demo: `examples/demo_flight.py`. Left: only the old hand-written reports in
the other project, which are not replaced yet.

**Goal.** One place defines what simulation output looks like and what it contains, so every run
looks good and also gives the data out.

**What the user asked for**
- A file that defines the layout and the content of the console output.
- Two levels: a summary, and more detailed information on request.
- Plain functions, no CLI. Examples from the user: `flight.info_all`, `flight.info_aero`
  "or something like this" (names not final).

**To settle when this is designed**
- Sections beyond `all` and `aero`: e.g. summary, launch/rail, motor, trajectory, landing, model
  selection.
- Return the data as well as print it, so the same numbers can be used in scripts.
- Placement. The core must not print (rule I1 in `architecture-stage1.md`), and L0-L4 must not
  import `rocket_physics.presentation`, which is the layer reserved for human-readable output.
  `flight.info_aero()` therefore needs a small wrapper around `SimulationResult` in that layer (or
  in the consumer project), not methods on `SimulationResult` itself.
- `info_aero` needs data the result does not carry today: drag, Mach and coefficient histories are
  not stored in the trajectory.
- Replaces the hand-written reports in `cles-fx27/simulation-3` (`fx27_pro54_flight.py`,
  `__init__.py`).
