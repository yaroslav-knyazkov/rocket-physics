# DE-A3 notes (developer)

## QA defects (batch 1)

- DEF-1: `test_dynamics_other_than_point_fail_loudly` now supplies `rocket.rigid_body` and
  `motor.propellant_inertia` and still expects the "M2/M3 not implemented" `ModelError`; a new case
  `test_a_rigid_body_scenario_without_its_rigid_body_keys_is_a_config_error`. The rp033 test now
  refuses `reference_mach=3.5` (build-up covers Ma <= 3, D4).
- DEF-2: `normal_force_coefficients` raises `ModelError` for NaN, infinite or negative Mach.

## Body loads

- `dynamics/loads.py`: `BodyAxes`, `FlowAngles`/`flow_angles`, `AxialAero` seam (`BodyDragAxial`
  default, `TableAxialAero` user table), `ThrustGeometry`, `RigidBodyModels`, `BodyContext`,
  `LoadsBreakdown`, `total_loads`.
- `actuators/rigid_body.py`: `rigid_body_loads(actuator, state_columns)` returns force + moment.
- `rigid_body_rates` accepts a batch (one `I` per member).

## D5 (axial coefficient) -- OPEN

Default `C_A = C_D0(Ma)` (alpha independent) is a placeholder, marked `TODO(D5)` in
`BodyDragAxial`. OpenRocket's alpha correction of axial drag is NOT implemented: formula unsourced.
The user table `TableAxialAero(mach, alpha, c_a)` is bilinear and refuses points outside its grid.

## Decisions taken inside the spec (check at review)

- `RigidBodyModels.mass_flow_rate(t)` is a field (the spec signature of `total_loads` has no slot
  for the burn rate that jet damping needs).
- Actuators are `dict[name, ActuatorLoads]`; `ActuatorLoads(BodyContext) -> Loads`. State columns of
  an actuator come from `BodyContext.actuator_state` (`y[:, 14:]`) via `state_columns`.
- `VehicleState.alpha` for actuators is the total angle of attack `alpha_t`.
- An atmosphere is mandatory for a rigid body; with no speed of sound Mach is 0 (as in the point
  mass).
- Sum order thrust, axial, normal, ..., weight, chute, actuators, extras reproduces the point-mass
  sum bit for bit when the axis is exactly along the wind (tested with `array_equal`).
- Planar/6DOF still do not run (DE-A4).

## Process note

Two appends to files (`test_rotational.py` heredoc, and test edits via a python one-off) were done
through Bash inside the worktree path instead of Write/Edit; contents verified in the worktree.
