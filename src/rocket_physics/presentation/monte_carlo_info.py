"""`MonteCarloInfo`: a Monte Carlo study, printed (`info_*`) or read as data (`data_*`).

    study = MonteCarloInfo(api.run_monte_carlo(config, samples=200))
    study.info_summary()
    study.info_all()

What each section holds is in `layout.py`.
"""

from __future__ import annotations

from typing import Any

from rocket_physics.presentation.layout import MONTE_CARLO_SECTIONS
from rocket_physics.presentation.render import SectionInfo
from rocket_physics.types.monte_carlo import MonteCarloResult


class MonteCarloInfo(SectionInfo):
    sections = MONTE_CARLO_SECTIONS

    def __init__(self, result: MonteCarloResult) -> None:
        self.result = result

    def info_summary(self) -> None:
        self._print("summary")

    def info_statistics(self) -> None:
        self._print("statistics")

    def info_inputs(self) -> None:
        self._print("inputs")

    def info_landing(self) -> None:
        self._print("landing")

    def info_failures(self) -> None:
        self._print("failures")

    def data_summary(self) -> dict[str, Any]:
        return self._data("summary")

    def data_statistics(self) -> dict[str, Any]:
        return self._data("statistics")

    def data_inputs(self) -> dict[str, Any]:
        return self._data("inputs")

    def data_landing(self) -> dict[str, Any]:
        return self._data("landing")

    def data_failures(self) -> dict[str, Any]:
        return self._data("failures")
