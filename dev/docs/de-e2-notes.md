# DE-E2 notes (pad alignment, liftoff)

- `estimation/alignment.py`: `align_on_pad(accel, gyro, dt=, spec=AlignmentSpec, magnetometer=/field_ned= | pad_roll_deg=)`
  returns `PadAlignment(attitude, gyro_bias, covariance, tilt_std, heading_std)`; `triad_attitude`, `dcm_to_quat`.
  `AlignmentError` when the second vector is parallel to gravity (e.g. field at the pole) or no gravity is read.
- TRIAD with gravity primary; works on a vertical rail (tested at 90 and 85 deg, any roll).
- No-magnetometer path: `pad_roll_deg` = compass azimuth of the horizontal projection of the body y axis.
  Same TRIAD, with that horizontal vector as the "field". Heading std = `pad_roll_std_deg`.
- Heading std = sqrt(mag noise / sqrt(N) / |m_h| ^2 + declination^2 + (tan(dip) tilt)^2); verified against the
  observed spread over 300 noisy runs (25 %), and heading error is linear in mag noise.
- Covariance: tilt/heading spreads are NED, rotated into the body error frame (`q_true = q Exp(dtheta)`).
- `ErrorStateEkf` new kwargs: `zupt_std` (starts on PAD), `liftoff_threshold_g=2.0`, `liftoff_samples=3`;
  `process_imu(f, w, dt)` = predict + ZUPT on pad + liftoff detector; `phase`, `liftoff_time`.
  Samples over the threshold skip the ZUPT. Existing `predict()` unchanged (no state machine).
- Pending LaTeX: `dev/docs/latex-pending/de-e2.tex`; labels `eq:estimation:triad`, `eq:estimation:liftoff`.
- Tests: `test_alignment.py`, `test_ekf_pad.py`.
