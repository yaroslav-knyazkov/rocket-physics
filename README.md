# rocket-physics

A pure, importable Python library for rocket trajectory and stability simulation, control
implementation and optimization. It has no command-line interface, no console entry point, and no
application shell: it is a dependency, consumed by run files and projects that live in separate
repositories.

## Status

**Currently implemented:**

- Dynamics: point mass, planar 3DOF and 6DOF rigid body (`dynamics = "point" | "planar" | "6dof"`),
  with OpenRocket-style aerodynamics including drag at angle of attack and supersonic fins up to
  Mach 3. A 6DOF state can be reduced to a planar start (`rocket_physics.simulations.reduction.reduce`).
- Sensors (IMU, barometer, GPS, magnetometer error models) and an error-state EKF.
- Monte Carlo runs and sensitivity analysis.
- CSV export, and output and input plots.

**Not implemented:** optimizations, parameter sweep and ensemble simulations.

## Install

The package is not published. Install it from a local checkout in editable mode:

```bash
# In the consumer's project (uv-managed)
uv add --editable /path/to/rocket-physics

# In this repository, for development
uv sync
```

The optional `plots` extra adds matplotlib for the output and input dashboards (`uv sync --extra plots`
in this repository). CSV export needs no extra.

## Usage

The public surface lives in `rocket_physics.api`. A scenario is a TOML file (or the equivalent dict);
this is the flight from `examples/demo_planar.py`:

```python
import tomllib
from pathlib import Path

import rocket_physics.api as api

# Scenario from TOML: the keys of examples/demo_6dof.toml (all values are placeholders)
scenario = tomllib.loads(Path("examples/demo_6dof.toml").read_text(encoding="utf-8"))
scenario["dynamics"] = "planar"  # "point" | "planar" | "6dof"
scenario["integration"]["duration"] = 30.0

result = api.run_simulation("flight", scenario)

print(result.trajectory.t.shape)  # time samples, shape (N,)
print(result.trajectory.position_site.shape)  # launch-site axes (North, East, Down)
print(result.apogee_agl)  # apogee above the pad, m
print(result.provenance.model_selection)  # which model was used for each family
```

Scenario keys that matter most:

- `dynamics` selects the model: `point` (point mass), `planar` (3DOF in the vertical plane of the rail)
  or `6dof`. `planar` and `6dof` need `[rocket.rigid_body]`.
- In `[rocket.rigid_body]`, `axial = "openrocket"` (the default) uses the OpenRocket-style body-axis axial
  force, including drag at angle of attack. `axial = "table"` takes `axial_table` instead: C_A against Mach
  and `alpha_deg`, with `alpha_deg` spanning 0 to 180 degrees.
- An `[avionics]` block adds sensors and the error-state EKF (`[avionics.ekf]`). `baro_bias_state` defaults
  to on when a barometer is fitted; set it explicitly to override.
- Working examples: `examples/demo_6dof.toml` (rigid body), `examples/demo_rocket.toml` (point mass), and
  `examples/demo_avionics.toml` (the `[avionics]` block that `examples/demo_ekf.py` appends to `demo_6dof.toml`).

For sensor and EKF runs with a controller, actuator or consumer, use
`api.run_flight_from_scenario(scenario, controller=..., actuator=..., consumer=...)`. The `consumer` is
called with each `NavEstimate` of the `[avionics]` loop; see `examples/demo_ekf.py`.

## Examples

Run from the repository root, for example `uv run python examples/demo_planar.py`. Every number in the demos
is a placeholder for a made-up rocket.

- `examples/demo_flight.py [samples] [workers]`: one flight printed in full, then a Monte Carlo study
  (default: 150 samples on all cores).
- `examples/demo_planar.py [duration_s]`: the same rocket as planar 3DOF and as point mass, compared.
- `examples/demo_6dof.py [duration_s]`: full 6DOF flight with a crosswind.
- `examples/demo_reduction.py`: reduce a 6DOF state at burnout to a planar start and predict the apogee.
- `examples/demo_ekf.py [duration_s]`: flight with noisy sensors and the EKF; estimate against truth at apogee.
- `examples/demo_input_plots.py [output_folder]`: input dashboards, drawn before any flight (needs the
  `plots` extra).
- `examples/demo_kalman.py`, `examples/demo_reaction_wheel.py`: standalone demos of a barometer/accelerometer
  height filter and of reaction wheels.

For more context, see the physics documentation in `dev/docs/latex/models/` (LaTeX) and the
architecture guide in `dev/docs/architecture-stage1.md`.

## Running tests

```bash
# Default suite (excludes the perf and validation markers)
uv run pytest

# Validation tests (opt-in): EKF consistency, reduction
uv run pytest -m validation

# Performance budget tests (opt-in)
uv run pytest -m perf

# The crosscheck marker (differential tests against v1) selects nothing yet: no tests carry it
```

**Note:** Use `uv run pytest`, not `pytest` alone — the project is managed by uv, which ensures
dependencies and Python version are correct.

## Documentation

**Physics:** The equations of motion, model assumptions, and numerical methods are derived in
`dev/docs/latex/` as a LaTeX document. Start at `dev/docs/latex/main.tex` or build with
`make -C dev/docs/latex/`.

**Code–docs coupling:** Every equation meant for implementation carries a `\label{eq:...}` in the LaTeX,
and each implementing function has an `Implements: eq:...` docstring. The script `tools/check_model_docs.py`
(run as a test) verifies that code and LaTeX stay in sync — if you write a LaTeX equation and don't mark
it `\simtodo` or implement it, the test fails.

**Architecture and tickets:** `dev/docs/` also holds the stage-by-stage build plan
(`task-stage1.md`) and architectural decisions (`architecture-stage1.md`) — process artifacts, alongside
the `latex/` product document.

## For consumers

Applications such as simulation-3 use the library; it is not part of this repository. If you are using
this package from another project:

1. Install via editable path (`uv add --editable <path-to-rocket-physics>`).
2. Import from `rocket_physics.api`: `list_models`, `list_simulations`, `validate`, `run_simulation`,
   `register_model` (to extend with your own models).
3. Pass configurations as dicts (automatically validated to `Scenario`) or pre-validated `Scenario`
   objects.
4. All physics is deterministic and pure: no I/O, no global state, no randomness by default.

## For contributors

1. Clone the repository and ensure Python 3.12 or 3.13 is available.
2. Install the development dependencies: `uv sync`.
3. Run tests: `uv run pytest`.
4. All code changes must include tests; use `hypothesis` for property-based tests on invariants.
5. If you add or modify an equation, update `dev/docs/latex/models/<family>.tex` first, then update
   the code, then run `uv run pytest tests/test_model_docs.py` to ensure they stay in sync.

## License

MIT
