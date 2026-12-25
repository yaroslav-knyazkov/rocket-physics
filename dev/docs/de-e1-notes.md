# DE-E1 notes (error-state EKF core)

- `estimation/ekf.py`: `ErrorStateEkf`, `NominalState`, `NavEstimate`, `InnovationStats`, `EkfNoise`,
  `EkfSnapshot`, `to_cg`, `as_vertical_estimate`, measurement models (`*_model` return `(h, H)`).
- `estimation/kalman.py`: `gated_update` (+ `GatedUpdate`, `gate_threshold`); `predict`/`update` unchanged.
- Own quaternion helpers live in ekf.py: `estimation` may not import `dynamics` (layering test).
- `F` is `I + A dt` plus the `dt^2/2` position terms and the exact rotation `Exp(w dt)^T` for the attitude
  block, so it matches the discrete prediction (finite-difference test).
- Replay hooks (DE-E3): `snapshot()` / `restore()` store nominal, P, last f, w. GPS velocity uses the body
  rate of the last `predict`.
- One magnetometer vector observes only 2 attitude angles (turn about the field is not visible); yaw
  needs a second vector (accelerometer, via motion) or a prior.
- Synthetic NEES (15 states, 6 seeds): 11.7-20.3, mean about 15.
- `NavEstimate.std(name)` takes names from `ERROR_STATE_NAMES`.
- Pending LaTeX: `dev/docs/latex-pending/de-e1.tex`; labels in `PENDING_DOC_LABELS` block `# DE-E1`.
