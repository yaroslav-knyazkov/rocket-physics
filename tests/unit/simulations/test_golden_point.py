"""The point mass is bit-identical to the flights captured before the `Dynamics` seam (DE-T0).

`tests/golden_point.py` holds the scenarios and the capture; the arrays are in
`tests/data/golden_point.npz`.
"""

from __future__ import annotations

import numpy as np
import pytest
from golden_point import GOLDEN, SCENARIOS, arrays_of


@pytest.fixture(scope="module")
def golden() -> dict[str, np.ndarray]:
    with np.load(GOLDEN) as stored:
        return {key: stored[key] for key in stored.files}


@pytest.mark.parametrize("name", sorted(SCENARIOS))
def test_point_flight_matches_its_golden_exactly(name: str, golden: dict[str, np.ndarray]) -> None:
    now = arrays_of(SCENARIOS[name]())
    stored = {k.split("/", 1)[1]: v for k, v in golden.items() if k.startswith(f"{name}/")}
    assert now.keys() == stored.keys()
    for key, array in now.items():
        assert np.array_equal(array, stored[key], equal_nan=array.dtype.kind == "f"), key
