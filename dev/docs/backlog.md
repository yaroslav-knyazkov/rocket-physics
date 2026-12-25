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

- [x] Thrust corrected for ambient pressure: `motor.reference_pressure` (control branch).
- [x] Propellant use that follows the thrust curve: `motor.propellant_use` (control branch).
- [ ] Centre of mass over time: on the stage 4 branch, not merged.
- [ ] Moment of inertia over time: pitch value, full tensor, and grain inertia.
- [ ] Static margin history, then the static stability analysis.
- [ ] Gravity that weakens with height, with its matching direction; then the J2 correction.
- [ ] Stop at the ground, and the basic descent events (apogee, impact).
- [ ] Simplified parachute descent, with a given drag coefficient and area.
- [x] Rail friction (`site.rail_friction`); the reaction force on the rail is not reported.
- [ ] Small leftovers of the descent work (`qa-report-descent.md`, round 2):
  - [x] D6: a moving member held on the ground now lands.
  - [x] D7: `impact(..., landings=...)` is exact; without it the docstring says "estimate".
  - M1: the "too stiff" error can quote an absurd number of pieces.
- [x] Cut the step at burnout (control branch): the step that started at burnout burned
      `mdot dt / 6` too much; fixed for every flight (apogee shift in `flight-control-notes.md`).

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

## Post-processing add-ins (added 2026-12-25, approved by the user)

**Goal (user).** Turn trajectory output into design decisions: component drag, structural loads,
CFD-based drag optimization, fin sizing. Each is built and tried in `simulation-3` first, then moved
into this repo as an add-in. It starts after the CSV export and the plots (`wt/flight-export`).

**Decided by the user**
- "Weight (cost)" of a parameter means its influence on the result.
- The first goal is maximum apogee: optimize the aerodynamics first, add mass later.

**Order**

1. [ ] Apogee sensitivity: rank the dispersed Monte Carlo inputs by their influence on apogee. This
       is also the first half of step 3.
2. [ ] Component drag over time, `c = sum c_i`.
   - One flight: the drag of each part at every step. `DragBreakdown` (`openrocket/buildup.py`)
     already splits the coefficient by drag type (friction, nose, transitions, base, steps, fin
     pressure, parasitic), but friction is one term for the whole vehicle: a split by part needs
     work.
   - Monte Carlo: a few numbers per part and run (peak, value at max q, impulse lost), shown as the
     median with a 5-95 % band. Full curves come from flying chosen samples again.
3. [ ] CFD part 1, what matters: use the ranking to choose the few parameters worth a CFD sweep, and
       extract `c_i(Mach)`; `c_i(Mach, alpha)` once there is an angle of attack.
   - Few points: 3 Mach numbers now, 3 x 3 with alpha later. Proposal: let the points correct the
     theoretical curve instead of fitting a free curve, since three points cannot show the transonic
     peak. Needs a short research step on extrapolation methods.
4. [ ] CFD part 2, sweet spot: from the drag curves, find the design with the highest apogee. The
       mass of each part joins later; lift after 3DOF.
5. [ ] Structural loads.
   - The structures team defines parts, joints and supports. Forces are functions of the flight
     state, `F(t, Mach, q, alpha, acceleration, ...)`, swept along the trajectory to give axial
     force, shear, bending and torsion along the rocket. Bending and shear first.
   - Worst case, per section and load type: the instant with the lowest margin (allowable / load);
     the largest internal load until allowables exist. Candidates: max q * alpha, max thrust or
     acceleration, rail exit, gusts, parachute opening.
   - A point mass has no angle of attack, so no real bending or shear. Until 3DOF: an assumed alpha
     from a gust, about atan(wind / speed).
   - The parachute model opens almost at once, so its peak force is not a design load yet.
   - **Example from the user:** `temp/rocket_loads_2.m.txt` (main repo, untracked MATLAB script).
     It defines sections (length, diameter, wall, weight), joints (screws, bolt circle, allowable),
     point masses, motor, fins, brake and parachutes, then marches N, V and M from nose to tail with
     inertia relief (free body: the acceleration balances the applied forces). The loads must close
     to zero at the tail. It ends with the load on the worst screw and a screening stress.
   - Keep from it: the input structure, the march, the closure check, the joint and screw model.
   - Change: its worst case combines limits typed by hand (top speed, largest angle, peak thrust at
     the same time). Replace them with the states of the trajectory and of the Monte Carlo runs, and
     keep the typed limits as an optional conservative envelope.
   - Not in it: torsion, local fin loads, buckling, hole stress. It is planar, quasi-static and
     subsonic (it warns above Mach 0.8).
   - First test: reproduce the numbers of the script for the same inputs, then sweep a trajectory.
6. [ ] Fin sizing (needs 3DOF for the full version): vary span, chords, sweep, thickness and
       position against mass, drag and lift. Constraint: a minimum static margin, which sets the
       normal force slope and the centre of pressure. Fin flutter is a likely second constraint.
   - Stability map, from the user's plot in `temp/` (WhatsApp image, 2026-12-25): the largest
     allowable normal force slope of the air brakes against fin size, fin location and brake location.

**Watch out.** Apogee does not always rise when mass falls: a light rocket loses more speed to drag
while coasting. So mass must enter through the simulation, not as a simple penalty.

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
