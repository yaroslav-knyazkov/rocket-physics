# Input plots notes

- Data comes from `simulations.scenario_models.resolve_scenario_models` / `rigid_body_from_scenario` (the sim's own seams), registry via `api._get_model_registry()` (private accessor: api has no public "resolve models" call; flagged as risk).
- No power-on / power-off C_D0 exists in the library (one `drag_coefficient(mach)`), so one C_D0 curve is drawn.
- No user axial table is wired into a scenario (`TableAxialAero` is only a class), so `InputData(axial=...)` takes an optional override.
- Default axial seam (`BodyDragAxial`, TODO D5) ignores alpha, so the C_D(M, alpha) family collapses onto C_D0 until D5 is resolved; a user table shows the real family.
- Static margin is vs Mach at liftoff/burnout mass (vs time would need a flight Mach history).
- Env: matplotlib only in `cles-fx27/simulation-3/.venv` (read-only use). Ruff from stage4-aero venv: clean.
- Tests: 14 new in `tests/unit/test_presentation_input_plots.py`, plus layering/package-structure/existing plot tests pass.

## Round 2
- Dashboards mirror plots.py: overview, aerodynamics, mass, propulsion (thrust, mass flow, impulse), environment; single-panel functions kept. `plot_inputs_dashboard` (15 panels) replaced by `plot_inputs_overview_dashboard`.
- quantities/layout/render are console+CSV machinery (no plot role), so not reused; plots reuse plot_style and the same _dashboard/_grid pattern.
- Kink at Mach 1.5 is correct: normal_force.py bridges linearly Ma 1..SUPERSONIC_START_MACH (1.5) between (3.40) and (3.41). Shading now (1.0, SUPERSONIC_START_MACH) read from that constant; the earlier 0.8-1.2 was a hardcoded convention.
