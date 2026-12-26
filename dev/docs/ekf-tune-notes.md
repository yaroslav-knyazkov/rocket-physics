# EKF tune notes (developer, worktree ekf-tune)

## 1. Diagnosis of the descent-velocity gap (planar/6DOF 1.79 vs point 1.23)

- No canopy in the demo flight (events: rail_exit, burnout, apogee, ground_impact): the `attitude_released` hypothesis does
  not apply. Truth is NOT the problem: noise-free strapdown of the logged IMU truth (trapezoid) with the true attitude
  reproduces the true IMU-point velocity to <2e-3 m/s over the flight (sensing/omega_dot/lever-arm are consistent).
- Noise-free flight (all sensors noise off): filter velocity error in descent reached 0.03 m/s (2.3 sigma) when the body
  spun at ~3 rad/s. Cause: `propagate_nominal` rotated the specific force with the attitude at the START of the step
  (`R_k f`); the body turns inside the step, so the integral lags by half a step, a first-order error ~ (dt/2) w x a
  that is systematic (not averaged out) while the rocket tumbles tail-first. The point mass has small `w` -> small error.
- Fix: midpoint strapdown `a = R_k Exp(w dt/2) f + g`; `F` matched (VEL/POS wrt ATT, accel bias, new gyro-bias terms).
  Test first: `test_a_turning_body_integrates_the_specific_force_at_the_midpoint_attitude` (failed with 0.10 m/s error,
  passes). Noise-free descent velocity error 0.03 -> 0.003. N=12 noisy (seeds 5000..): descent velocity NEES 1.79-ish -> ~1.0.

## 2. Attitude optimism (1.3-1.7) is not process noise

- `q_scale.angle` 1.6 / 3 / 10 (N=24, seeds 5000-5023, planar): attitude coast 1.94 -> 1.92 / 1.86 / 1.65 only: the gyro
  white-noise Q is negligible against the alignment / bias terms. `q_scale.gyro_bias` multiplies a zero walk (test IMU
  has `rate_random_walk = 0`), no effect. So no Q retuning: the cause is structural.
- Ablation (sensor noise off one at a time): accelerometer noise/bias off -> attitude NEES 0.47-0.70; mag off -> 0.1-0.3;
  gyro noise off -> unchanged (1.83). The accelerometer errors drive the attitude optimism.
- Cause: `align_on_pad` started with a DIAGONAL covariance. The tilt is read from the biased mean specific force, so the
  tilt error IS the accelerometer bias seen from the rocket (`d theta = -J_f b`, ~ `[f]x/|f|^2`), correlation ~1; the filter
  started at `b_hat = 0` and treated them as independent, optimistic once thrust is not along gravity (the demo launches
  within 0.03 s of alignment, so ZUPT never learned the correlation).
- Fix: `P_theta,theta` and `P_theta,b_a` built from the TRIAD response `J_f`, `J_m` (central differences), see
  `dev/docs/latex-pending/ekf-tune.tex`. Test first: `test_tilt_error_and_accelerometer_bias_are_correlated_as_stated`.
  Planar N=24 (5000-): attitude burn/coast/descent 1.40/1.94/1.78 -> 1.00/1.34/1.09; N=100 (5000-5099): 1.03/1.04/0.99.

## 3. Position vertical optimism (z 2.06 at coast)

- The barometer height is `isa_height(p) - isa_height(p_pad)`; `p_pad` is a mean of 100 noisy readings (0.017 m), one constant
  error that the 15-state filter does not model (rms 0.017 m against a vertical sigma 0.025 m).
- `baro_bias_state = true` models it (alignment already gives its initial sigma): planar N=100 (5000-5099) position
  0.92/1.23/1.28 -> 0.82/1.06/1.07 (burn/coast/descent), z comp coast 1.61 -> 1.11.
- Default changed: `EkfSpec.baro_bias_state: bool | None = None` = "on whenever a barometer is fitted" (`AvionicsSpec.baro_bias_estimated`).
  `False` keeps 15 states; explicit `True` without a barometer still raises.

## 4. Tuned values

- `q_scale`: unchanged (all 1.0) - not justified by evidence (see 2). Structural fixes only, so little room to overfit:
  picked on seeds 5000-5023, validated on seeds 1000-1099 (the study) and 5000-5099.


## 5. Final

Study N=100 seeds 1000-1099 (4 workers, 22.7 min): planar=6DOF NEES position 0.85/1.05/1.08, velocity 0.74/0.91/1.08,
attitude 0.95/1.04/1.00. Full suite 1796 passed, 15 skipped; ruff check/format clean. Old/new pinned tuning: none changed
in tests (no test pinned the old defaults); new tests: midpoint strapdown, tilt/bias correlation, baro-bias default.
