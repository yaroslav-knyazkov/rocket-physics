"""Demo: the inputs of the made-up 6DOF rocket, drawn before any flight is run.

    python examples/demo_input_plots.py [output.png]

Drag and normal-force data against Mach, mass, centre of mass and inertia over the burn, the
thrust curve, the atmosphere and the wind: what the simulation is fed, so it can be checked by eye
before the outputs are trusted. Needs the `plots` extra (matplotlib).
"""

from __future__ import annotations

import sys
import tempfile
import tomllib
from pathlib import Path

from rocket_physics.presentation import plot_inputs_dashboard, save_figure

SCENARIO = Path(__file__).with_name("demo_6dof.toml")


def main(path: Path | None = None) -> Path:
    """Draw the inputs dashboard of the demo scenario to a PNG; return its path."""
    scenario = tomllib.loads(SCENARIO.read_text(encoding="utf-8"))
    if path is None:
        path = Path(tempfile.mkdtemp(prefix="rocket_demo_inputs_")) / "inputs.png"
    return save_figure(plot_inputs_dashboard(scenario), path)


if __name__ == "__main__":
    print(f"inputs dashboard written to {main(*(Path(a) for a in sys.argv[1:2]))}")
