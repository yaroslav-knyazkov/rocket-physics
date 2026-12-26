# DE-E3 notes (delayed GPS replay)

- `ErrorStateEkf(replay_horizon=s)` keeps `_ImuStep`s (snapshot before the step, readings, dt) and a log of
  applied updates (`_LoggedUpdate`, a closure each) for `replay_horizon` seconds. 0 = no history.
- `update_gps_delayed(t_meas, position, velocity, hstd, vstd, vel_std, lever)`: restores the start of the step
  containing `t_meas`, predicts the partial step, applies the fix, redoes the rest of the steps AND the other
  updates (baro, mag, ZUPT, earlier delayed fixes) in time order. Exact for the linearised filter; the fix may fall
  mid-step. Result equals an on-time update (test, 1e-8 m).
- Fix at/after now -> plain `update_gps`; future -> `ValueError`; older than the buffer or buffer off ->
  `ReplayBufferError` (a `ValueError`) with the buffer start and a hint to raise `replay_horizon`.
  The caller (DE-E4) decides what to do with it; there is no silent fallback.
- During a replay the rejection counters of re-run updates are not double counted (restored after); gates may
  decide differently on a re-run, which is intended. `innovations` holds the last re-run values.
- Phase (PAD/FLIGHT) is not rewound by a replay.
- Cost: one predict per stored step after `t_meas`, at most `replay_horizon * IMU rate`.
- Pending LaTeX: `dev/docs/latex-pending/de-e3.tex`, label `eq:estimation:gps-replay`.
