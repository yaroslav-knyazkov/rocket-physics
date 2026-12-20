"""`FlightInfo`: a finished flight, printed (`info_*`) or read as data (`data_*`).

    flight = FlightInfo(api.run_simulation("flight", config))
    flight.info_summary()      # a few headline numbers
    flight.info_all()          # every section
    flight.data_aero()         # the numbers of the aero section, as a dict

What each section holds is in `layout.py`.
"""

from __future__ import annotations

from functools import cached_property
from typing import Any

import rocket_physics.api as api
from rocket_physics.config.scenario import Scenario
from rocket_physics.errors import ConfigError
from rocket_physics.presentation.layout import FLIGHT_SECTIONS
from rocket_physics.presentation.render import SectionInfo
from rocket_physics.simulations.flight_history import FlightHistory
from rocket_physics.types.results import Landing, SimulationResult


class FlightInfo(SectionInfo):
    sections = FLIGHT_SECTIONS

    def __init__(self, result: SimulationResult) -> None:
        if not result.config_echo:
            raise ConfigError(
                "this result carries no scenario; run it with api.run_simulation('flight', ...)"
            )
        self.result = result
        scenario = api.validate(result.config_echo)
        self.scenario: Scenario = scenario

    @cached_property
    def history(self) -> FlightHistory:
        """Mach, dynamic pressure, drag, ... along the flight; worked out on first use."""
        return api.flight_history(self.scenario, self.result)

    @property
    def landing(self) -> Landing | None:
        return self.result.landings[0]

    def event_time(self, kind: str) -> float | None:
        return next((e.time for e in self.result.events.events if e.kind == kind), None)

    def info_summary(self) -> None:
        self._print("summary")

    def info_launch(self) -> None:
        self._print("launch")

    def info_motor(self) -> None:
        self._print("motor")

    def info_trajectory(self) -> None:
        self._print("trajectory")

    def info_aero(self) -> None:
        self._print("aero")

    def info_landing(self) -> None:
        self._print("landing")

    def info_control(self) -> None:
        self._print("control")

    def info_models(self) -> None:
        self._print("models")

    def data_summary(self) -> dict[str, Any]:
        return self._data("summary")

    def data_launch(self) -> dict[str, Any]:
        return self._data("launch")

    def data_motor(self) -> dict[str, Any]:
        return self._data("motor")

    def data_trajectory(self) -> dict[str, Any]:
        return self._data("trajectory")

    def data_aero(self) -> dict[str, Any]:
        return self._data("aero")

    def data_landing(self) -> dict[str, Any]:
        return self._data("landing")

    def data_control(self) -> dict[str, Any]:
        return self._data("control")

    def data_models(self) -> dict[str, Any]:
        return self._data("models")
