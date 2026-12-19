# RP-033 notes

- `ModelSelection.params` now also accepts `list[float]`. TOML has no null, so a table config goes in via `model_dump(exclude_none=True)`.
- `atmosphere.isa` was already registered; registry test already renamed. No new scenario TOML: the table is ~165 points, so the test builds the scenario dict from `demo_rocket.toml` and the geometry-built table.
- Early failure (item 5): `flight.py::_require_speed_of_sound_if_aero_needs_mach` probes the aero model with NaN Mach when the atmosphere has no speed of sound; non-finite drag -> `ModelError`.
- QA defects: D-3 (UserWarning from `build_tabulated_aero_config`), D-5 (`_require_valid_grid`: empty/NaN/inf/negative/non-ascending), D-6 (`static_margin` rejects non-finite diameter).

## Demo flight (strong motor 1000-1500 N, vertical, ISA, launch at 100 m)

Apogee, m (flight / independent scipy):
- constant CX0 = table value at Mach 0.3 (0.3886): 1871.09 / 1871.16
- coasting table: 1511.19 / 1511.23
- burning table (whole flight): 1523.83 / 1523.88
- switched coast/burn at burnout (scipy only): 1514.64

## Power-on vs power-off

`_aero_drag_from_models` drops `t`, and `AeroModel.coefficients(flow, controls)` has no burning flag, so one run uses one table. Simplest clean option: the coasting table for the whole flight. It is 3.4 m (0.2%) below the switched run, i.e. slightly conservative (more drag). Switching needs either time passed to the aero adapter or a burn-flag in `FlowState`/`ControlState`: a protocol change, not done.
