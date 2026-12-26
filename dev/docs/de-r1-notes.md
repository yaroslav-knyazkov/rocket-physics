# DE-R1 notes

- `simulations/reduction.py`: `reduce(state, wind_hint, method, *, t, frame, rail_azimuth_deg) -> PlanarStart`;
  `ReductionReport`; `wind_from_attitude`. State: (14,) / (1,14) 6DOF or planar, or (7,) point mass (axis = unit v_rel, omega 0).
- Wind hint: None | vector | profile `h -> (3,)` (h from `frame.altitude`, else `-Down`). The planar wind keeps
  the in-plane part plus the vertical component (spec had in-plane only; keeping w_D keeps v_p - w_p = v_rel exact).
- Fly it: `Planar(rigid, start.plane_normal)` = `start.dynamics(rigid)`, `y0=start.y0`, `t_grid` from `start.t0`,
  `rail_length=None`, `air_velocity=start.air_velocity(frame)`, `stop_at="apogee"`. `start.point_state` for point-mass predictors.
- `run_flight(stop_at="apogee")` / `march(stop_at_apogee=True)`: the run ends at the end of the grid step in which
  every member has passed apogee, so the last sample is up to one step past it; a start that is already descending
  (and not on the rail) raises `ConfigError`. `t_grid[0] != 0` needed no change (verified by the tail test, incl. burnout jump).
- `shear_bound` V_min = max(|v_rel . e_p|, 1 m/s) (my choice; spec left V_min open). Test: air-relative error under shear
  is inside eps_D * (vacuum apogee - drag apogee): holds in the test case.
- Label doc: `eq:projection:air-plane`, `eq:projection:attitude` pending in `tests/test_model_docs.py` (DE-R1 block); text in
  `dev/docs/latex-pending/de-r1.tex`.
