# DE-E5 notes: consistency study, liftoff detection, reduction height convention

## 1. `reduce()` height convention (DE-R2 finding)
- `simulations/reduction.py::reduce` reads a wind profile at the height above the pad, `-Down` (`-pos[2]`), the convention of
  the library's wind models. `frame` stays in the signature (and in `PlanarStart.air_velocity(frame)`) but no longer changes
  the height (`del frame`). Docstrings (module, `reduce`, `_profile`) say so.
- `shear_bound` uses the same height.
- Test: `tests/unit/simulations/test_reduction.py::test_a_profile_hint_is_read_at_the_height_above_the_pad_not_the_site_altitude`
  (site elevation 1400 m).
- `tests/validation/test_reduction.py`: `_hint` workaround removed (it passes `models.air_velocity` at `-h`); results identical
  for the study cases (site elevation 0 there). The "15 ruff E501" were not present in this tree (`ruff check` clean on the file).

## 2. Liftoff detection
- `ErrorStateEkf(..., liftoff_threshold_g=None, liftoff_samples=3, pad_specific_force=None, pad_specific_force_std=0.0,
  liftoff_fraction=0.1, liftoff_sigmas=6.0)`:
  - `liftoff_threshold_g` given: absolute `|f| > n g0` (old behaviour, an override);
  - else `pad_specific_force` given: `|f| > f_pad + max(fraction f_pad, sigmas s_f)` (any T/W > 1.1 triggers);
  - else fixed 2 g (old default, so direct callers and old tests are unchanged).
- ZUPT is also held back above `0.5 (f_pad + threshold)` (accelerometer trend), and two gated-out baro / GPS updates in a row
  on the pad end the pad phase (`_note_rejection`; an accepted baro/GPS update resets the count).
- Config: `[avionics.ekf] liftoff_fraction = 0.1`, `liftoff_sigmas = 6.0`. `[avionics] liftoff_threshold_g` is now `float | None`
  (default `None` = relative); `liftoff_samples` as before. `examples/demo_avionics.toml` and `tests/data/avionics_block.toml`
  still set `liftoff_threshold_g = 1.5` (valid, an absolute override): the examples owner may drop the key to use the new rule
  (not touched here: `examples/` belongs to DE-D1).
- Loop: `Avionics._start_up` passes the mean and sample std of `|f|` of the pad readings.
- Result on the demo rocket (T/W 1.85, noisy): liftoff at t = 0.03 s (was after ~0.5 s of ZUPT pulls), velocity NEES in the
  first 0.5 s 18 -> 2.3 (per 3 dof, one seed).
- Tests: `tests/unit/estimation/test_ekf_pad.py` (5 new: 1.85 g triggers, 1.2 g triggers and pad noise does not, ZUPT held back
  on a trend, absolute override, two baro rejections).

## 3. Point-mass velocity NEES after apogee: cause and fix
- Cause: not an attitude flip in the filter. The point mass turns its axis with the air-relative velocity (zero-roll frame), so
  near apogee, where the airspeed is smallest, the body rate reaches ~2.3 rad/s. `BodyKinematics.alpha` is zero for that model.
  The IMU truth was built from `a_cg + alpha x r + omega x (omega x r)` with `alpha = 0`, while the truth velocity of the IMU
  point (`v + omega x r`) does change by `Delta omega x r`: the filter integrated a specific force that left out an impulse of
  `Delta omega x r` (0.2 m/s with an IMU 0.5 m from the CG): velocity z-score 11, NEES 70-140 after apogee. A truth-model
  inconsistency, not a filter fault.
- Fix: `Sensing._angular_acceleration` takes the backward difference of the rate when the model reports a rate but no `alpha`
  (point mass, canopy-held member). A rigid body keeps its own `alpha`. Test:
  `test_the_point_mass_imu_truth_has_the_angular_acceleration_its_velocity_needs` (error < 0.05 m/s; was 0.21).
- After: point velocity NEES in descent 0.85 per dof (study table).

## 4. The study (`tests/validation/test_ekf_consistency.py`, marker `validation`)
- Cases: point, planar, 6dof, 6dof-crosswind (4 m/s from North, rail azimuth East), gps-loss (planar), baro-port-error (planar).
  `EKF_STUDY_RUNS` (default 6) flights each, `EKF_STUDY_WORKERS` (default 4) processes; whole file ~3.5 min on 4 workers.
- The flight (zero wind) is deterministic; only the sensor noise changes with the seed, so IMU samples line up and the ensemble
  NEES is taken per sample. The log has the sigma of each error-state component, not the full covariance: **diagonal NEES**.
- Outputs: `temporary/ekf_consistency_<case>.md` (tables) -> `dev/docs/ekf-consistency-study.md`.
- Spec says "100 flights"; the default here is 6 (limited by wall time, ~10 min budget). Larger N through the env var:
  `EKF_STUDY_RUNS=100 EKF_STUDY_WORKERS=6` would take ~1 h.
- The demo scenario starts with ignition at t = 0, so the pad phase is 3 samples; the pad row says little.

## LaTeX
`dev/docs/latex-pending/de-e5.tex`, labels `eq:estimation:liftoff-relative`, `eq:sensors:kinematic-alpha`
(in `PENDING_DOC_LABELS`, block `# DE-E5`).

## Context7
No library questions came up (numpy/scipy `chi2.ppf` only).
