# Input plots notes

- Data comes from `simulations.scenario_models.resolve_scenario_models` / `rigid_body_from_scenario` (the sim's own seams), registry via `api._get_model_registry()` (private accessor: api has no public "resolve models" call; flagged as risk).
- No power-on / power-off C_D0 exists in the library (one `drag_coefficient(mach)`), so one C_D0 curve is drawn.
- No user axial table is wired into a scenario (`TableAxialAero` is only a class), so `InputData(axial=...)` takes an optional override.
- Default axial seam (`BodyDragAxial`, TODO D5) ignores alpha, so the C_D(M, alpha) family collapses onto C_D0 until D5 is resolved; a user table shows the real family.
- Static margin is vs Mach at liftoff/burnout mass (vs time would need a flight Mach history).
- Env: matplotlib only in `cles-fx27/simulation-3/.venv` (read-only use). Ruff from stage4-aero venv: clean.
- Tests: 14 new in `tests/unit/test_presentation_input_plots.py`, plus layering/package-structure/existing plot tests pass.
