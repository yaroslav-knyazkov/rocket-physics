# DE-A4 notes (developer): planar 3DOF runs

## What changed
- `dynamics/rigid_body.py` (new): `make_rigid_rhs` (the shared 14-column RHS; `normal=None` is the 6DOF case for DE-B1),
  `hold_in_plane` (re-projection after a step), `planar_sources` (wind in the plane only), `pitch_frequency` /
  `check_step_size` (step guard), `rigid_body_aux` (per-sample outputs).
- `dynamics/models.py`: `Planar(rigid, normal)`. The `Dynamics` protocol gained `world`, `canopy_open`, `check_step`,
  `aux` (`PointMass`: identity / no-op / `{}`; the test double in `test_dynamics_seam.py` got the same four).
- `dynamics/rail.py`: `rail_plane_normal`, `rail_attitude`, `rigid_from_rail_state` (`eq:rail:attitude`).
- `dynamics/loads.py`: `air_around` factored out of `total_loads` (same arithmetic); `LoadsBreakdown` also carries
  `flow`, `mach`, `dynamic_pressure`.
- `simulations/scenario_models.py`: `rigid_body_from_scenario`, `dynamics_from_scenario` (`"6dof"` still a `ModelError`
  mentioning M3).
- `simulations/flight.py`: dynamics from the scenario; the pad state of a rigid body has `quat = rail attitude`;
  `dynamics.world(sources)`; aux of the model joins `Trajectory.aux`; two `UserWarning`s (CP forward of CG at rail exit;
  flow from behind, `alpha_t > 90 deg`); `axis_elevation/azimuth` come from `quat` for rigid layouts.
- `simulations/march.py` (not in the ticket's boundary list, needed by "canopy switch" and "step-size guard"):
  `dynamics.check_step(...)` at the start of each step for members that fly; after an event is applied, a member whose
  first canopy has just opened goes through `dynamics.canopy_open` and logs `attitude_released`.
- `types/trajectory.py`: `attitude_released` joins `EVENT_KINDS`.
- `simulations/flight_history.py`: `FlightHistory.body` (alpha, beta, alpha_total, x_cg, x_cp, static_margin,
  pitch_moment, pitch_rate); empty for the point mass.
- LaTeX pending: `dev/docs/latex-pending/de-a4.tex`; labels `eq:flight:planar-constraint`, `eq:rail:attitude` in
  `PENDING_DOC_LABELS`.

## Behaviour worth knowing
- Wind is projected on the plane on the rail too (`Dynamics.world`), so a planar flight does not change with wind across
  the plane. With wind in the plane the rail phase is the point mass bit for bit (tested).
- Aux outputs are computed after the run from the stored states, with the body loads only (no actuator, no extra force);
  samples after the canopy released the attitude are NaN.
- Step guard: `omega_n dt > 0.3` at the start of a step -> `ModelError` with the `max_step` that would pass.
- Under a canopy: member is a point mass (force = `total_force`, `omega = 0`, `quat` frozen at its value at opening).
  Spec §5.3 says `quat` should then *follow the zero-roll frame*; that frame (`zero_roll.py`) belongs to DE-S2, so the
  attitude is frozen here and sensors will take the zero-roll frame from the point-mass path.

## Weathercock-limit cross-check: what the numbers say (deviates from spec 13.4)
Spec 13.4 expects the planar apogee to converge monotonically to the point mass's as `C_Na` and `|C_mq|` grow. It does
not, for two reasons found while testing:
1. Scaling `|C_mq|` with `C_Na` over-damps the weathercock (slow mode `2 sigma / w_n^2` stays constant), so there is
   no convergence at all; the test scales `C_Na` only (damping fixed).
2. The apogee is a bad metric: near apogee the relative wind swings through 90 degrees, the small-angle model
   `C_N = C_Na alpha_t` gives forces that grow with `C_Na` and `alpha_t` (up to pi), and the apogee error is
   non-monotone (demo rocket, 8 m/s wind, x1, x4, x16, x64: 14.2, 7.2, 3.0, 5.4 m).
The test instead compares the position 3 s into a strong-thrust flight (x3 thrust, 88 deg rail, 4 m/s wind in the
plane): error 23.7, 15.8, 10.4, 8.0 m for `C_Na` x1, x4, x16, x64. It shrinks slowly: the time to turn after rail exit
goes as `1/sqrt(C_Na)`, and the thrust that follows the velocity amplifies the early difference. Step-size halving
changes none of these numbers beyond 1e-7 m. No bug found: with `alpha ~ 0` the planar and point-mass forces agree.

## Not done / open
- Axial-table config slot (`TableAxialAero`): the schema slot is not in spec §10 nor in DE-A1; not added. The default
  stays `BodyDragAxial` (D5 placeholder).
- D5 itself is still open (`C_A = C_D0`, no alpha correction).

## Risks
- The linear model `C_N = C_Na alpha_t` and `F_A = -q S C_A e_x` are only valid for small alpha. Flow from behind
  (a ballistic descent after apogee without a canopy; a flip at apogee) gives a *negative* drag along the axis and a
  normal force that grows to `C_Na pi` at `alpha_t = pi`. The run warns; it does not stop. Spec §4.3 accepts this.
- Speed: a planar step costs ~4 ms (one run to landing ~10 s of CPU); `np.cross` in `loads.py` dominates the profile.
