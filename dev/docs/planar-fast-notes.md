# planar-fast notes

## Profile (demo scenario, CPU time, before)

Plane-locked 6DOF (`Planar(reference=True)`): ~4.9 ms/step CPU (6.2 ms wall, quiet machine), 1200 steps.
No single hot spot: `total_loads` ~60% (3x3 rotation matrices, einsum, cross, flow angles with
where/arcsin, quaternion rate, 3x3 solve), `air_around` 0.14 ms/call (shared), `mass.at` 0.08,
`check_step` 0.3 ms/step (recomputes the air and mass stage 1 recomputes), `after_step`
(`quat_from_matrix` rebuild) 0.06 ms/step. The shared model calls (air, mass, aero tables, thrust)
are ~0.3 ms per RHS call and are what is left; the rest was numpy call overhead at N = 1.

## Result

- 12 s of the demo (1200 steps): reference 5.5 s CPU, dedicated 1.5 s CPU = 3.6x per step.
- Full demo_planar (120 s, 9963 steps, to the ground under the canopy): 74.5 s -> 16.8 s CPU = 4.4x
  (open-canopy steps skip the rigid-body loads). Apogee identical to all printed digits.
- State history vs reference: max relative error 1.3e-13 (vs column max), same `t` grid, same events.

## Design (no contract change)

- State stays 14 columns; march/events/rail/sensors/EKF untouched. `Planar(rigid, n, reference=False)`;
  `reference=True` keeps the old RHS, `after_step` and `check_step`.
- `dynamics/planar_body.py`: the quaternion of a planar rocket is `cos(th/2) a + sin(th/2) b` with fixed
  unit quaternions a = q(e_h, n, down), b = a (x) (0,0,1,0). The RHS reads (cos th, sin th) from q (one 4x2
  product), computes the in-plane force components (body x, z) and the pitch moment with scalars, and
  writes dq/dt back through the same basis. Identical to the 6DOF + lock: same unnormalised RK4 stage
  quaternion, `theta` from q/|q| like `rotation_matrix`.
- N == 1 (the predictor): Python floats. N > 1, actuators, extra forces, open canopies: numpy vector path.
  All-canopy members skip the rigid loads.
- Fallback to the reference RHS / `hold_in_plane` when the state leaves the plane family (quat residual
  > 1e-12, |v.n| > 1e-9 m/s, non-horizontal normal): never a different answer, only slower.
- `StepCache`: `check_step` works out air/mass/slope once and stage 1 of the following RK4 step reuses it.
- `MassProperties.pitch_properties(m)` = `(x_cg, I_yy)` of `at`, bit-identical, no 3x3 tensor.
- `rigid_body.refuse_long_pitch_step/refuse_long_damping_step` made public (one message text for both paths).

## Tests

- `tests/unit/dynamics/test_planar_fast.py`: derivatives vs reference (N=1, N>1, unnormalised q, wind across,
  actuators + extra forces, fallbacks), hold_in_plane, step guards (same message), cache hit/miss, mass shortcut.
- `tests/unit/simulations/test_planar_fast_flight.py`: whole flights vs reference (headwind, crosswind,
  canopy to the ground, statically unstable) to 1e-9; `perf`-marked >= 3x check.

## Not done / notes

- LaTeX: equations unchanged (same physics), nothing in `latex-pending`.
- Shared `air_around` / aero model calls (~0.3 ms per RHS) are the floor; speeding those would touch the
  point-mass path (goldens) and was left alone.
- Context7: not needed (numpy only).
