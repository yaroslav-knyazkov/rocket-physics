# Cleanup 2026-12-26 notes

## Done
- `dev/docs/architecture-dof-ekf.md`: example block now documents the `baro_bias_state` default (None = on with a barometer, 16 error states; false = 15) with a pointer to `dev/docs/ekf-tune-notes.md`; D5 section carries a note that it is implemented per `architecture-alpha-drag.md` (the `C_A := C_D0` placeholder in section 3.3 is superseded).
- `examples/demo_avionics.toml`: explicit `baro_bias_state = true` replaced by a comment on the default.
- `tests/data/avionics_block.toml`: key removed. The only user (`test_the_example_toml_block_runs_in_every_model...`) asserts 16 states, which the default gives. Other tests set the flag inline and do not read this file.
- Stale comments in `src/`/`examples/`: none found. `dynamics/loads.py` already says OpenRocketAxial is the default and `BodyDragAxial` is an oracle; no `TODO(D5)`, no "C_A = C_D0" leftovers, no 1.0-1.5 straight-line bridge text.
- Tests: avionics + config + test_model_docs 249 passed; ruff clean.

## Dev venv for worktrees (nothing created or installed)
`pyproject.toml`: `requires-python >=3.12,<3.14`, build backend `uv_build`, extras `plots = [matplotlib]`, `dev = [pytest, hypothesis, ruff, mypy]`. System Python is 3.13.15, uv is not on PATH.

Unverified (not run) pip route, from a worktree root; `pip` fetches `uv_build` via build isolation:
```
python -m venv .venv
.venv\Scripts\python.exe -m pip install -e ".[plots,dev]"
.venv\Scripts\python.exe -m pytest
```
Preferred if uv gets installed (`pip install uv` or winget): `uv sync --extra plots --extra dev`, then `uv run pytest`.
A venv per worktree costs a full install each time; an alternative is one shared venv plus `PYTHONPATH=<worktree>/src` (what is done now with `stage4-aero/.venv`). Caveat: if the shared venv has an editable install of another tree, `PYTHONPATH` must come first (it does).

## api.run_flight_from_scenario
- Added `api.run_flight_from_scenario(config, *, progress=None, n_members=1, flight_duration_s=None, controller=None, actuator=None, consumer=None)`; validates, resolves the registry via `_get_model_registry()`, delegates to `simulations.flight` (no behaviour change). Test: `tests/unit/test_api_flight.py` (identical trajectory/metrics/consumer calls vs the internal call).
- `demo_ekf.py` now uses the api. `demo_reduction.py` left as is: it also needs `run_flight`, `resolve_scenario_models`, `make_step_grid` (internals by design).
- No `resolve_models` accessor: it would return the internal `ScenarioModels`; `InputData` keeps `api._get_model_registry()` (presentation is in-package).

## Lines to add to CLAUDE.md profile (env traps)
- uv is not on PATH on this machine; `uv run ...` in the profile does not work as written. Use `python -m pytest` from a venv.
- Worktrees have no venv of their own: run tests with the shared interpreter `...\rocket-physics-worktrees\stage4-aero\.venv\Scripts\python.exe -m pytest` and `PYTHONPATH=<worktree>\src` (a `;`-separated path list on Windows), otherwise the editable install of another tree is imported.
- Full `pytest` takes minutes; scope runs to touched modules and run the full suite in the background.
