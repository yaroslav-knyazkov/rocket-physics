"""L5 optional impure sidecar: result -> human form (markdown/text, matplotlib Figure objects).

Nothing in L0-L4 may import this package (Seam 4). Requires the `plots` extra for plots.py.

`FlightInfo` and `MonteCarloInfo` print a flight or a study; `layout.py` is the one file that
defines what they print."""

from rocket_physics.presentation.flight_info import FlightInfo
from rocket_physics.presentation.monte_carlo_info import MonteCarloInfo

__all__ = ["FlightInfo", "MonteCarloInfo"]
