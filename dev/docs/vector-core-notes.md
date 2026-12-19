# vector-core notes (EF-2, EF-3, EF-4)

Spec: `dev/docs/architecture-eci-frames.md` §3, §6.1-6.6, §7, §8, §10, §15.

## Design choices (deviations from the spec text)

- Drag stays `drag(t, altitude, V)` (EF-1). Density and speed of sound are read inside that
  callable, so `Surroundings.at` returns gravity, `v_air` and altitude only, not density.
- Layout kind is `"point_cartesian"`; `LaunchFrame` is flat only (`earth="flat"`), other values rejected.
- `run_flight` is not branched: the cartesian model needs a rail direction that `run_flight`'s
  arguments cannot carry. New entry point `simulations/point_flight.py::run_point_flight`
  (EF-5 replaces `run_flight`).
- Heading is NaN when the horizontal speed is below `REST_SPEED_EPS` (a vertical flight has no heading).

## Ticket log
- EF-2 done: `types/frames.py` (LaunchFrame, flat only), `point_cartesian_state`, `Trajectory.frame` + accessors; tests `tests/unit/types/test_point_cartesian.py`.
- EF-4 done (all three tickets finished cleanly, commit-ready): `dynamics/rail.py`, `simulations/point_flight.py`
  (`run_point_flight`, `run_point_flight_from_scenario`), `flight.py` gained `resolve_scenario_models`
  (pure extraction, old behaviour unchanged), tolerances in `tests/tolerances.py`, tests in
  `tests/unit/simulations/test_point_flight.py`. `rail_direction_ned` in `dynamics/frames.py`.
- Rail rules: a member starts on the rail only if it is at the pad and moves along the rail (airborne
  start is free); `rail_length` must be > 0 (`ConfigError`, NaN too).
- Step hook: `extra_forces` entries are `f(t, step, pos, vel) -> (N,3)`; rhs signature `rhs(t, y, step)`.
  No noise model. `air_velocity(t, pos)` is the seam for wind and later Earth rotation.
- Results (FX27 parameters, constant atmosphere, 0.01 s, landing vs scipy): old model error at 89.998 is
  0.015 s / 0.80 m; new 0.0003 s / 0.000 m. At 84 and 89 both are 0.045 / 0.008 m (thrust-kink stepping).
  Old vs new over the whole flight: 1.2e-6 m (45), 3e-7 (84), 1.3e-7 (89), 1.2e-4 (89.9, as in spec §10).
- CPU time of a 120 s flight (12000 steps): old 5-7 s, new 8-9 s (about 1.3-1.7x), numpy call overhead.
- Known limits: per-member `thrust`/`mass_flow_rate` arrays do not work for the one-member release step
  (same as the old loop). `heading` is NaN also for exactly vertical motion.
`dynamics/{axis,surroundings,translational}.py`, vector forces in `forces.py`; tests in `tests/unit/dynamics/test_vector_forces.py`, `test_translational.py`.

## EF-5: the vector point mass replaces the old one

Deleted (src): `dynamics/rhs_point.py`, `rhs_planar.py`, `rhs_6dof.py`, `select.py`,
`simulations/point_flight.py`, `net_axial_force`, the old `point_state` layout (`h,V,theta,psi,m`), the
`d` field of `State` and `layout`. Schema version is 2; a v1 file is refused with a hint
(`config/_migration_hints.py::schema_version_hint`), see `scenario-migration-stage4.md`.
Layout kind is now `"point"` (`point_state()`, 7 columns: pos 3, vel 3, mass).
New/renamed: `simulations/flight.py` (loop: `run_flight`, `run_flight_from_scenario`),
`simulations/scenario_models.py` (model resolution), `tests/flight_helpers.py`.
`dynamics/axis.py` now has `norm`, `direction` (zero below `REST_SPEED_EPS`) and `point_mass_axis(v_hat, rail)`;
`drag_vector` takes the unit relative velocity, so the unit vector is computed once per RHS call.
Planar and 6DOF stubs are gone; `run_flight_from_scenario` raises `ModelError` for `dynamics != "point"`.

Results: `SimulationResult.apogee_agl` (per member), `landings` (`Landing|None` per member: time, north,
east, ground_range, speed), `metrics["apogee_agl"]` (max). `apogee` is still above sea level. QA minors:
M2 `rail_length` must be finite and > 0 (`site.rail_length` has `gt=0, allow_inf_nan=False`; `run_flight` too);
M3 `rail_exit_speed` is NaN per member that never was on the rail and absent from the metrics if none was.

Frozen from the old V/theta model before removal (no independent reference for the demo with its own
atmosphere/aero/85 degree rail; `tests/unit/simulations/test_flight_scenario.py`, rtol 1e-8, 0.01 s,
120 s): apogee 158.749008511 m, apogee_time 4.44 s, rail_exit_speed 10.008529884 m/s, impact t
7.924986606867973 s, speed 33.44979191447737 m/s, ground range 28.305055202447228 m (East), apogee AGL
58.74900851106412 m. The vector model gives 158.749008519, 7.924986606638, 33.449791914, 28.305055144.

Tests dropped (the form they tested is deleted) or moved:
- `test_point_flight.py`, `test_rail_phase.py`: replaced by `test_flight.py` (core loop, rail, scipy
  landings at 45/84/89/89.9/89.998/90 degrees, M2/M3) and `test_flight_scenario.py`.
- `test_rhs_point.py`, `test_rail_rhs_holddown.py`, `test_rhs_planar.py`, `test_rhs_6dof.py`, `test_select.py`:
  they exercised the deleted RHS functions and selector; the hold-down and the RHS are covered in
  `test_translational.py` and `test_flight.py`.
- `test_point_cartesian.py`: merged into `test_state.py` / `test_trajectory.py`.
- Old-layout accessors and `d=1/2/3` tests, `test_agrees_with_the_old_point_mass` (replaced by the scipy
  landings and the frozen numbers above), "inclined agrees across `d`", the spy test of the resolved
  RHS factory, `net_axial_force` tests, `rail_elevation_to_flight_path_angle` and
  `rail_azimuth_to_heading` tests in `test_frames.py`, tolerance `POINT_VECTOR_VS_OLD`.

LaTeX: `Implements:` moved (`eq:flight:m1-vector`, `eq:rail:kinematics` to the vector code; `eq:flight:m1` is
a derivation, `\notsim`), all "coded on the stage 4 branch" markers removed and the labels of
`latex-interim-notes.md` connected (aerodynamics build-up modules, `config/geometry.py`, static margin,
centre of mass, viscosity). `backlog.tex`, `model-inventory.tex`, `flight.tex`, `rail.tex`, `states.tex`,
`atmosphere.tex`, `mass.tex`, `stability.tex` updated.

Performance (demo, 120 s, 12000 steps, no numba): old model about 4.0 s, vector model 5.5-8 s on this
(noisy) machine. Profile: `unit` / `norm` via `np.linalg.norm` and `np.where` were the top cost (25%).
Cheap win taken: one `einsum` norm and one `direction` call per RHS evaluation instead of two
normalisations (`drag_vector` takes `v_hat`). The remaining time is numpy call overhead on small arrays
(`total_force`, `Surroundings.at`, the drag callable); going further needs structural changes, not done.

## EF-6: wind as a vector

`WindModel.velocity(height, t)` returns `(..., 3)` in North, East, Down (height above the pad, `-Down`).
Adapters: `zero` (now a zero vector), `uniform` (`speed_m_s`, `direction_from_deg`: the direction the
wind blows FROM, clockwise from North; air moves the other way), `profile` (`heights_m`, `speeds_m_s`,
`directions_from_deg`; North and East components interpolated linearly, end values held; rejected: unequal
lengths, not strictly rising heights, negative speed). Wiring: `scenario_models.air_velocity_from_wind`
-> `Surroundings`; `forces.py` is unchanged. The result's `model_selection` lists the wind. No power-law
profile. Tests: `tests/unit/models/test_wind.py`, `test_flight_wind_scenario.py` (landing against scipy
for constant wind from East, from 250 degrees, and a 3-row table; zero speed identical to no wind).
Note: the point mass points its axis into the relative wind, so thrust leans into a headwind and the
landing moves downrange, not back.
FX27-like case (parameters of `test_flight.py`, 84 degrees, azimuth 133, 0.01 s), wind from the East:
0 m/s: apogee 3388.48 m AGL, landing 54.215 s at N -769.76, E 825.47 m; 5 m/s: apogee 3321.36 m AGL,
landing 53.643 s at N -744.93, E 1428.62 m. Run time 2.0 s for 58 s of flight.
Demo scenario, 5 m/s from the East (rail points East): landing east 96.57 m (calm 28.31 m), 6.679 s.

## QA final fixes

Fixes of QA-D1..D7 (`dev/docs/qa-report-final-integration.md`); tests in
`tests/unit/test_qa_final_integration.py`.

- D1: `ProfileWindConfig` columns are finite floats (`allow_inf_nan=False`).
- D2: the Mach check no longer samples four points. `TabulatedAero.drag_depends_on_mach` says it
  exactly (some `cx` node differs). A model without that attribute is probed on 1201 Mach numbers
  from 0 to 6 plus 10 and 20; Mach 0 is in the grid because that is what a flight without a speed
  of sound uses. Remaining limit: for a custom model the probe is a grid, so a bump narrower than
  0.005 in Mach could still pass; such a model should define `drag_depends_on_mach`. The attribute
  is optional and not part of the `AeroModel` protocol.
- D3: `api.validate` now builds each selected model's config through the registry
  (`scenario_models.check_model_parameters`) and raises `ConfigError` naming the scenario path
  (for example `environment.wind`). `api.py` already owns the registry, so layering is untouched
  (`config/` still does not see it). The same conversion is used when a run builds the models, so
  `run_simulation` gives the same error. Remaining: validate now also needs the model names to be
  registered (it did not before); errors raised inside a model constructor (after its config
  passed) are not converted.
- D4, D5, D6: doc and comment corrections only (migration guide, stale module names, aerodynamics.tex).
- D7: `WindModel.velocity(height, t)`; `air_velocity_from_wind` asks the model once for two heights
  and raises `ModelError` unless the answer has shape `(2, 3)`, before any integration.
