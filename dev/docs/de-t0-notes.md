# DE-T0 notes: layout-driven march and the `Dynamics` seam

## What changed
- `dynamics/models.py` (new): `Dynamics` protocol (`layout`, `free_rhs`, `on_rail_state`, `after_step`,
  `at_rest`), `PointMass` (today's RHS, `after_step` returns `y` itself), `rest_state(layout, y, mass, down)`.
  `body_axes` and `canopy_open` from spec §3.4 are NOT in the protocol yet: nothing calls them before the
  rigid-body tickets (YAGNI); add them with the first model that needs them.
- `simulations/march.py`: reads `pos`/`vel`/`mass` columns through `dynamics.layout.slices`; `FlightModels`
  has a `dynamics` field (default `PointMass()`) and `free()` delegates to it; `after_step` runs after each
  accepted RK4 step and each canopy piece (inside `_free_step`, so also after bisected sub-steps), never in stages;
  landing/hold use `Dynamics.at_rest`; `StepStart.rates()` = full `dy/dt` `(N, n_state)` (on the rail: pos rate,
  vel rate along the rail, mass rate, zeros elsewhere); `StepStart.acceleration()` is now a method = `rates()[:, vel]`.
- `simulations/flight.py`: `run_flight(..., dynamics=None -> PointMass())`, `y0` width checked against the layout
  (`ConfigError`), `Trajectory.layout = dynamics.layout`. `dynamics != "point"` still raises `ModelError`.
- `types/state.py`: `planar_state()` / `sixdof_state()` = 14 columns.
- `types/trajectory.py`: accessors (`position_site`, ...) work on any layout that has the field (the old
  "point only" guard is gone; a layout lacking the field raises `ConfigError`).
- `dynamics/attitude.py`: `quat_multiply`, `quat_exp` (rotation vector -> quaternion), `quat_from_matrix` (q0 >= 0).
- Kept intact: `require_axial`, `axial_only=False` on the rail.

## Layout table (`planar`, `6dof`; `point` is the first 7 columns)
| columns | field |
|---|---|
| 0:3 | pos (NED, launch-site axes) |
| 3:6 | vel |
| 6:7 | mass |
| 7:11 | quat (scalar-first, body to NED) |
| 11:14 | omega (body axes) |

## Goldens
`tests/golden_point.py` (scenarios + capture) -> `tests/data/golden_point.npz` (~0.5 MB), captured from the
unchanged code before any edit. Compared with `np.array_equal` by `tests/unit/simulations/test_golden_point.py`:
`demo_full` (rail, ISA, wind profile, tabulated drag, drogue at apogee + main at height),
`demo_no_chute_wind`, `demo_still_vertical`, `demo_air_brake` (control loop + actuator extra force),
`monte_carlo_member` (member 1 of the demo dispersion), `raw_chute_no_rail` (free start, 2 members, constant
atmosphere, steady wind, two canopies), `rail_friction_thrust` (tilted rail, friction, burnout, 2 members).
Compared arrays: `t`, `y`, every aux log, event times and kinds.

## Odd / notes
- Changing `StepStart.acceleration` from a field to a method means a constructor now takes `rates` as 4th arg;
  one test helper (`test_control_fixes._start`) was updated (`np.zeros((1, 7))`).
- Env: PYTHONPATH separator on Windows is `;` (a `:` silently falls back to the stage4-aero checkout).
- `test_trajectory` "accessors only for point" test was replaced by two (accessors work on 14 columns; missing
  field raises) since the architecture now says the first seven columns are shared.
