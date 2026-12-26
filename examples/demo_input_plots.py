"""Demo: the inputs of the made-up 6DOF rocket, drawn before any flight is run.

    python examples/demo_input_plots.py [output_folder]

One dashboard per topic, each to its own PNG: an overview, aerodynamics (drag and normal-force
data against Mach), mass properties and propulsion over the burn, and the environment
(atmosphere and wind). It shows what the simulation is fed, so it can be checked by eye before
the outputs are trusted. Needs the `plots` extra (matplotlib).
"""

from __future__ import annotations

import sys
import tempfile
import tomllib
from pathlib import Path

from rocket_physics.presentation import (
    InputData,
    plot_inputs_aerodynamics_dashboard,
    plot_inputs_environment_dashboard,
    plot_inputs_mass_dashboard,
    plot_inputs_overview_dashboard,
    plot_inputs_propulsion_dashboard,
    save_figure,
)

SCENARIO = Path(__file__).with_name("demo_6dof.toml")
DASHBOARDS = {
    "overview": plot_inputs_overview_dashboard,
    "aerodynamics": plot_inputs_aerodynamics_dashboard,
    "mass": plot_inputs_mass_dashboard,
    "propulsion": plot_inputs_propulsion_dashboard,
    "environment": plot_inputs_environment_dashboard,
}


def main(folder: Path | None = None) -> list[Path]:
    """Draw every dashboard of the demo scenario to a PNG in `folder`; return the paths."""
    data = InputData(tomllib.loads(SCENARIO.read_text(encoding="utf-8")))  # models built once
    if folder is None:
        folder = Path(tempfile.mkdtemp(prefix="rocket_demo_inputs_"))
    return [
        save_figure(draw(data), folder / f"inputs_{name}.png") for name, draw in DASHBOARDS.items()
    ]


if __name__ == "__main__":
    for written in main(*(Path(a) for a in sys.argv[1:2])):
        print(f"written {written}")
