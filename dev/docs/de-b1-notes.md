# DE-B1 notes (developer): 6DOF runs

## What changed
- `dynamics/models.py`: `SixDof(rigid, normal, actuator_columns=0)`; `Planar` and `SixDof` share a `_RigidBody` base (rail state,
  rest, canopy release, pitch step guard). `SixDof`: `world` = identity (all wind components), `free_rhs` = `make_rigid_rhs`
  with `normal=None` (full Euler equation, nothing projected), `after_step` = unit quaternion, `check_step` also guards damping.
  With `actuator_columns = m` the layout is the 14 body columns plus an `actuator` field of `m` columns (`kind="6dof"`).
- `dynamics/rigid_body.py`: `attitude_unit`, `aerodynamic_decay_rate`, `check_damping_step` (`lambda dt <= 1`, `lambda =
  q S d^2 / 2V max(|C_lp|/Ixx, |C_mq|/Iyy)`; the roll term is the stiff one since `Ixx` is small), the RHS integrates the
  columns after `omega` from `LoadsBreakdown.actuator_state_rate` (frozen under a canopy).
- `dynamics/loads.py`: `RigidBodyModels.actuator_state_rates`, `LoadsBreakdown.actuator_state_rate` (both default empty).
- `actuators/rigid_body.py`: `rigid_body_state_rate`, `PerMember` (one-rocket actuators such as `ReactionWheels` serve the
  batch), `attach_actuator(rigid, name, actuator, n_states, first_column)`. `rigid_body_loads` unchanged (behaviour) apart from
  a shared helper.
- `simulations/scenario_models.py`: `dynamics_from_scenario` builds `SixDof` (the M3 `ModelError` is gone);
  `test_flight_scenario.py` now checks a 6dof scenario runs.
- Roll damping, roll forcing (`c_l0`), misalignment and jet damping were already in `total_loads` (DE-A3); this ticket makes
  them act (planar projected them away).

## Decisions made / things to know
- **No `I-dot omega` term** (spec 4.6): `I(t) domega/dt`, mass loss enters through the jet damping moment only.
- Wheels in a flight: attach with `attach_actuator`, build `SixDof(rigid, normal, actuator_columns=m)`, give `run_flight` a
  `y0` with `14 + m` columns (wheel momentum `h = J (Omega0 + a.omega)`; the pad state of `run_flight_from_scenario` has no
  wheels). The rigid inertia must be the body inertia *without* the wheel spin inertia. `ReactionWheels.max_step` is not
  checked by the flight (as in `run_rotation` it is the caller's job); there is no scenario-level wheel config yet
  (that is DE-E4 / the avionics block).
- 6DOF roll on the rail: `y_b = rail plane normal` at rail exit with zero body rate (the rail carries the moment).
- Under a canopy the member is still a point mass with frozen attitude (D8); wheel states freeze too.
- Step guard for damping is 6DOF-only (planar behaviour is unchanged); a planar step with huge `C_mq` is not refused.

## Tests (`tests/unit/simulations/test_flight_6dof.py`, 11)
6DOF = planar when no crosswind/misalignment (rtol 1e-9 over 12 s); crosswind leaves the plane (planar stays in it);
unit quaternion; damping step guard; torque-free asymmetric body: momentum (1e-8) and energy (1e-8 rel) conserved;
symmetric spinning body precession rate (1e-4); roll damping against `exp(-t/tau)` (1e-6); misalignment sign and size for
azimuth 0 and 90 deg; one wheel: body rate `T t / I`, wheel momentum `-T t`; three wheels: total momentum in NED constant.
Point-mass goldens and planar tests are unchanged and pass.

## LaTeX
No new `Implements:` label was added (everything used existed: `eq:aero:roll`, `eq:thrust:misalignment`,
`eq:flight:jet-damping`, `eq:actuation:wheel-body`); no `latex-pending/de-b1.tex`. `systems/flight.tex` may want a 6DOF
paragraph from the documentation agent.

## Risks
- Speed: a 6DOF step costs about the same as planar (~4-10 ms); a 12 s test flight takes ~15 s.
- The 6DOF run emits the same two warnings as planar (CP forward of CG at rail exit; flow from behind).
- `mypy` shows 5 errors, all pre-existing (`barrowman.py`, `loads.py` sums of `Loads`, `rigid_body.py` aux call).
