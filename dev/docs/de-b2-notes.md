# DE-B2 notes (developer): analytic and cross-model checks

Tests only; no production code changed, no bug found.

## Added
`tests/analytic/test_rigid_body_analytic.py` (+4 test functions, 5 cases; `_rigid`/`_fly` take mass, inertia, dynamics class):
6DOF wind tunnel equals the planar one (1e-9); vacuum throw parabola for Planar and SixDof; energy conserved in vacuum
for a tumbling asymmetric body under gravity (rtol 1e-8); energy strictly decreasing with drag and pitch damping.

`tests/unit/simulations/test_model_crosscheck.py` (5 cases, one marked `validation`): vertical no-wind apogee, apogee time
and alpha = 0 of 6DOF equal the point mass (1e-9); 6DOF = planar for head and tail wind in the plane (1e-9, 6 s);
weathercock limit across the plane for 6DOF vs point (position at 3 s under 3x thrust, `C_Na` x1/x4/x16, monotone and
< 0.6 of the first error; `validation`, ~18 s); planar = 6DOF in that weathercock set-up.

Rows of §13.3/§13.4 and where they are covered: torque-free axisymmetric/H and energy, misalignment, roll damping, wheels:
`test_flight_6dof.py` (DE-B1); wind tunnel and vacuum: analytic file; planar vertical = point and planar weathercock:
`test_flight_planar.py`; Reduction row: DE-R1.

## Findings
- A quaternion and its negative are the same attitude; 6DOF and planar runs can differ in sign (`q` vs `-q`) after a
  while. Cross-model comparisons use rotation matrices for those columns. Not a bug.
- The energy test with drag needs `alpha_total < 90 deg`: from behind the axial force `-q S C_A e_x` pushes the body
  (spec 4.3 accepts this, the flight warns). With a fast tumble energy rises; the test uses a slow tumble and asserts the
  angle bound.
- Spec 13.4 weathercock row (monotone apogee convergence, scaling `|C_mq|` too) stays as in de-a4-notes: the position under
  power is used and `C_Na` only is scaled.

## QA batch 2 fixes

- B2-D1: `csv_export._sources` skips `FlightHistory.body` in the dataclass loop and yields each body series
  (`alpha`, `beta`, `alpha_total`, `x_cg`, `x_cp`, `static_margin`, `pitch_moment`, `pitch_rate`) as its own column;
  units added to `quantities.py` (rad, m aft of nose, cal, N m, rad/s). Attitude `q_0..q_3` (scalar first) and
  `omega_x/y/z` already came from the state layout. No Euler columns (quaternion only). Point CSV unchanged.
  `test_presentation_csv.py` column count now `len(fields) - 3 + len(body)`.
- `crosswind_dropped` / `out_of_plane_force` are NOT in `FlightHistory.body` (planar-only, and the QA test requires
  planar and 6DOF CSVs to have identical columns); units are in `quantities.py` if they are added later.
- B2-D2: `check_damping_step(..., roll=False)` for planar (pitch damping only), called from `_RigidBody.check_step`;
  xfail removed from the QA test.
- B2-D3: unchanged, as agreed.
- Plots: simulation-3 venv (matplotlib 3.11, pytest) with PYTHONPATH on dof-ekf: all 13 single-flight plot functions run
  on planar and 6DOF results; `test_presentation_plots.py` 60 passed. Nothing to fix.
