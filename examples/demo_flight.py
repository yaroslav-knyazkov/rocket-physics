"""Demo: one flight of a made-up rocket, printed in full, then a Monte Carlo study of it.

    python examples/demo_flight.py            # 150 samples on all cores
    python examples/demo_flight.py 20 2       # 20 samples on 2 processes

The rocket and the spreads in `demo_rocket.toml` are placeholders, not data.
"""

from __future__ import annotations

import os
import sys
import tomllib
from pathlib import Path

# One BLAS thread per process: with many workers the default (a thread pool in each) can run
# out of memory. Set before numpy is imported; the worker processes inherit it.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")

import rocket_physics.api as api  # noqa: E402
from rocket_physics.presentation import FlightInfo, MonteCarloInfo  # noqa: E402

SCENARIO = Path(__file__).with_name("demo_rocket.toml")


def main(samples: int = 150, workers: int = os.cpu_count() or 1) -> None:
    scenario = tomllib.loads(SCENARIO.read_text(encoding="utf-8"))

    print("ONE FLIGHT")
    FlightInfo(api.run_simulation("flight", scenario)).info_all()

    print(f"\n\nMONTE CARLO, {samples} samples on {workers} process(es)")
    study = api.run_monte_carlo(scenario, samples=samples, workers=workers)
    MonteCarloInfo(study).info_all()


if __name__ == "__main__":  # the guard matters: worker processes import this file
    main(*(int(arg) for arg in sys.argv[1:]))
