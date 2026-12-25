"""L5 optional impure sidecar: result -> human form (markdown/text, CSV, matplotlib Figure
objects).

Nothing in L0-L4 may import this package (Seam 4). Requires the `plots` extra for plots.py.

`FlightInfo` and `MonteCarloInfo` print a flight or a study; `layout.py` is the one file that
defines what they print. `csv_export.py` writes them as CSV files."""

from rocket_physics.presentation.csv_export import (
    flight_columns,
    write_flight_csv,
    write_sample_csvs,
    write_study_csv,
)
from rocket_physics.presentation.flight_info import FlightInfo
from rocket_physics.presentation.monte_carlo_info import MonteCarloInfo

__all__ = [
    "FlightInfo",
    "MonteCarloInfo",
    "flight_columns",
    "write_flight_csv",
    "write_sample_csvs",
    "write_study_csv",
]
