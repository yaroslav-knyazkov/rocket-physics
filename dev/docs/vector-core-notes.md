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
