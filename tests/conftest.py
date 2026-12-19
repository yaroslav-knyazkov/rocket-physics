"""Shared pytest configuration for rocket_physics.

Shared fixtures live here only when more than one test module needs them.
"""

from __future__ import annotations

import json
import tomllib
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest

from rocket_physics.config.geometry import VehicleGeometry

_OPENROCKET_AERO_DIR = Path(__file__).parent / "data" / "openrocket_aero"


@pytest.fixture(scope="session")
def openrocket_aero_geometry() -> Callable[[str], VehicleGeometry]:
    """`name -> VehicleGeometry` for a cross-check vehicle in `vehicles.toml`."""
    with (_OPENROCKET_AERO_DIR / "vehicles.toml").open("rb") as handle:
        vehicles = tomllib.load(handle)["vehicles"]

    def load(name: str) -> VehicleGeometry:
        return VehicleGeometry.model_validate(vehicles[name]["geometry"])

    return load


@pytest.fixture(scope="session")
def openrocket_aero_oracle() -> Callable[[str], tuple[Path, dict[str, Any]]]:
    """`name -> (path, parsed oracle json)` for a cross-check vehicle in `expected/`."""

    def load(name: str) -> tuple[Path, dict[str, Any]]:
        path = _OPENROCKET_AERO_DIR / "expected" / f"{name}.json"
        return path, json.loads(path.read_text(encoding="utf-8"))

    return load
