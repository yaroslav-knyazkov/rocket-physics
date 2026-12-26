# DE-S2 notes: truth sensing for every model

- `dynamics/zero_roll.py`: `zero_roll_axes`, `zero_roll_rate` (spec 4.10; `pinned` mask = on the rail; `fallback_normal` = y_b of a
  vertical axis). Rate verified against the finite difference of the frame.
- `dynamics/models.py`: `Dynamics.body_axes(y, dy, v_rel, rail_direction, on_rail, released) -> BodyKinematics(R, omega, alpha)`.
  Point mass: zero-roll frame, alpha = 0, rail axes and omega = 0 on the rail. Planar/6DOF: quaternion, `y[omega]`, `dy[omega]`;
  a `released` member (canopy) follows the zero-roll frame (spec 5.3) -- the *sensor* attitude only. The stored `quat` in the
  trajectory is still frozen at opening (A4/B1; changing it is `rigid_body.py`/`march.py`, outside this ticket).
  `PointMass(rail_normal=None)` new optional arg (default (0,1,0)); pass `rail_plane_normal(az)` for a vertical rail.
- `simulations/avionics/sensing.py`: `Sensing(spec, seed, dynamics, surroundings, atmosphere, rail_direction, centre_of_mass,
  burning, released, member)`; `truth(start) -> Truth`, `imu_truth`, `imu`, `barometer`, `gps`, `magnetometer`. Builds the S1
  sensors with streams `imu.accelerometer`, `imu.gyro`, `barometer`, `gps`, `magnetometer`. Unfitted sensor -> `ConfigError`.
  IMU truth = R^T(a-g) + alpha x r + omega x (omega x r), a/alpha from `StepStart.rates()`, r from `x_cg(mass)`.
- `control/tasks.py`: `Task.pipelined` (no skipped starts; results arrive in order).
- LaTeX pending: `dev/docs/latex-pending/de-s2.tex`; labels `eq:flight:zero-roll-frame/-rate` in `PENDING_DOC_LABELS`.

## For DE-E4 / the orchestrator
- `released` is a callable `() -> bool` because `StepStart` carries no canopy flag; DE-E4 should bind it to the member's
  `attitude_released` event (march.py).
- `Dynamics` test double in `tests/unit/simulations/test_dynamics_seam.py` lacks `body_axes` (protocol, so only mypy sees it).
- Planar + released: the zero-roll frame uses the full wind, while the planar point-mass force uses the in-plane wind (minor).
- GPS loss limit uses the CG specific force `|a-g|`, not the IMU one.
- No GPS/baro dt other than the sample period is passed; the task layer sets the latency (use `pipelined=True` for GPS).
