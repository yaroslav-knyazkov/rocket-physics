# DE-A1 notes: rigid-body config

- `Rocket.inertia_dry`: `InertiaDry | None` (roll, pitch, yaw, all > 0, unknown keys refused). Was an untyped dict defaulting to `{}`; nothing in src read it.
- `Rocket.rigid_body`: `RigidBodySpec | None`: `c_mq` required, `c_lp` optional (required by `Scenario` for 6dof), `c_l0=0`, `normal_force` "buildup"|"table" (table required iff "table"), `jet_damping=True` (a switch, not a physical value).
- `Motor`: `propellant_inertia` (roll, pitch) XOR `grain` (length, outer_diameter, core_diameter; core < outer). `Motor` refuses both; `Scenario` requires one for planar/6dof. `nozzle_station` stays `None`: the consumer resolves "unset" to `rocket.length` (Motor does not see the rocket).
- `Misalignment`: angle_deg, azimuth_deg, offset_y, offset_z, zero defaults (= aligned).
- `Scenario._check_rigid_body_inputs` lists every missing key in one message.
- No LaTeX labels added; `examples/demo_rocket.toml` untouched (point scenario).
- Seen, not mine: `tests/test_model_docs.py` currently fails on `eq:estimation:ekf-update` / `eq:estimation:gate` (DE-E1's labels).
