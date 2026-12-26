# DE-E4 notes: the avionics loop in a flight

## What exists
- `simulations/avionics/loop.py::Avionics` has the interface of `FlightControl` (`times`, `before_step`, `force`, `histories`),
  so `run_flight(control=avionics)` runs it (`flight.py` now types `control` as the `FlightLoop` protocol).
  Tasks: IMU, barometer, GPS (`pipelined`, `latency`), magnetometer, optional consumer (`consumer_rate_hz` default = IMU
  rate, `consumer_latency`, `consumer_start`). One object serves one flight (second pass: `ConfigError`).
- `simulations/scenario_avionics.py::avionics_from_scenario` builds Sensing + Avionics from `[avionics]` and returns the
  dynamics to fly (a rigid body gets the actuator attached with `attach_actuator(.., n_states=0)`; a point mass gets
  `point_mass_force`). `run_flight_from_scenario(.., consumer=, actuator=)`; `controller=` with `[avionics]` is refused.
- `[avionics]` and a `[control]` law together: refused at validation (spec Q8).
- Config: `AvionicsSpec` gained `pad_readings, pad_roll_deg, liftoff_threshold_g, liftoff_samples, gate_probability, ekf
  (EkfSpec: baro_bias_state, q_scale{velocity,angle,accel_bias,gyro_bias}, replay_gps, zupt_std, pad_position_std,
  pad_velocity_std), consumer_rate_hz, consumer_latency, consumer_start`. `Scenario.avionics` (None by default), so
  `[dispersion.fields]` can vary any sensor number (`avionics.gps.sigma_horizontal`, ...). Example block:
  `tests/data/avionics_block.toml`.
- Results: `SimulationResult.sensor_log: SensorLog | None` (`types/results.py`): per-sensor `SensorSeries`
  (time, truth, measured), `ekf` series (truth vs estimate of IMU-point position/velocity/quaternion at every IMU sample),
  `ekf_sigma`, `rejected` per sensor (gate), `skipped` GPS fixes (`invalid`, `replay_buffer`), `liftoff_time`.
  `trajectory.aux` (per step): `est_position_{n,e,d}`, `est_velocity_*`, `est_q_0..3`, `est_axis_elevation/azimuth`, `est_roll`,
  biases, `est_*_std_*`, `nis_<sensor>`, `accepted_<sensor>`, `avionics_command`, `actuator_force`. All scalar columns
  (`Trajectory.aux` must be `(N, K)`), so `flight_columns` / `write_flight_csv` pick them up with no change.
- CSV of the sensor log: `presentation.sensor_tables(result)`, `write_sensor_csvs(result, dir)` (`sensors_<name>.csv`).
- Q from the specs (`filter_noise`): `N` (with burn term in quadrature while burning, via `ErrorStateEkf.set_noise`),
  bias walk `K^2 = K_rw^2 + 2 sigma_gm^2/tau`, `q_scale`. R: GPS sigma (+ position GM in quadrature), baro `height_std`,
  mag noise + hard iron + soft iron*|B| (+ burn bias while burning). P0: `align_on_pad` (TRIAD; magnetometer or
  `pad_roll_deg` = compass azimuth of body y on the rail, `rail_azimuth + 90` for the usual plane).

## Decisions made (small, within the spec)
- IMU readings enter the filter as the mean of two consecutive samples over the step between them (trapezoid). A baro/mag/GPS
  reading between two IMU samples first advances the filter to its time with the newest reading held (`predict` of a
  partial step), so no measurement is applied at a stale time (that was a `v * dt_imu` error otherwise).
- GPS: replay buffer = `latency + 3 IMU periods`; `ReplayBufferError` -> fix skipped, counted in `skipped["replay_buffer"]`.
  An invalid fix (NaN, receiver lost lock) -> `skipped["invalid"]`. `replay_gps = false` applies the fix as if current.
- The barometer sits at the IMU point (`Sensing.static_pressure/barometer(at_imu=True)`); the pad reference uses the CG
  (`at_imu=False`) so the height is that of the IMU point above the pad origin, consistent with the filter's position.
  Before this fix the vertical error was 0.16 m rms (the IMU is up to 0.6 m off the CG) against a sigma of 0.02 m.
- The filter keeps the datasheet noise numbers when `noise_enabled = false` (readings are then ideal).
- The motor-burning flag (for the burn noise terms) is the truth's `burning(t)`: a flight computer knows its own ignition.
- Initial position of the filter: the IMU point of the pad survey, `R_est * (x_cg - x_imu)`.
- Pad readings are taken at rest from a copy of the t = 0 truth with zero acceleration/rate and no wind pressure.
- `PointMass(rail_normal=rail_plane_normal(az))` is built by `dynamics_from_scenario` (sensors only; goldens unchanged).
- `StepStart.attitude_released` (march.py, additive, default None) carries the canopy flag for the sensing `released`.
- Test double `TaggedPointMass` got `body_axes`.

## Known limits / for E5
- Position NEES per dimension about 1-4 and velocity 2-5 on the demo rocket (planar, noisy); velocity NEES is about 18 in the
  first 0.5 s: the demo rocket's thrust gives only 1.85 g of specific force, below the 2 g liftoff threshold, so ZUPT updates
  keep pulling the velocity to zero for a few samples (the gate rejects most). Raising `liftoff_threshold_g` tuning is the user's.
- Point mass after apogee: its attitude follows the velocity at low speed, so rates are large; velocity NEES about 27 there.
- The filter does not model scale factor/misalignment (covered by `q_scale` only), and the accelerometer bias / tilt correlation
  from the pad alignment is not in P0.
- Wheels with a state in the scenario wrapper: not wired (pad state has no actuator columns); build the `SixDof(actuator_columns=m)`
  and `run_flight(y0=14 + m columns)` by hand. Only stateless actuators go through `consumer=/actuator=`.
- Under a canopy a rigid body is still a point mass with a frozen attitude (D8); the sensor attitude follows the zero-roll frame.
- Time: a 8 s flight with the full loop takes ~5-10 s (replay + per-step estimate copy).

## LaTeX
`dev/docs/latex-pending/de-e4.tex`, label `eq:estimation:ekf-noise-from-specs` (in `PENDING_DOC_LABELS`, block `# DE-E4`).

## Tests
`tests/unit/simulations/test_avionics.py` (point/planar/6dof): ideal tracking, no rejections, rates (sample counts and spacing),
logs, noisy consistency, reproducibility and per-sensor streams, GPS replay beats "as current", replay-buffer policy,
consumer + actuator timing, config refusals, no-magnetometer pad roll, Monte Carlo dispersion of sensor numbers, CSV, the TOML
fixture in all three models with a baro-bias state. `test_sensing.py` barometer test updated for `at_imu`.
