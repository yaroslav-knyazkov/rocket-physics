# Backlog

Ideas and to-dos that are not planned into a stage yet. LaTeX writing to-dos live in
`dev/docs/latex/rewrite-pending.md`.

## Consistent, readable console output (added 2026-12-19, user request)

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
