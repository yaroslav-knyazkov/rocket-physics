"""Fixtures of the opt-in `validation` suites (excluded from the default run)."""

from __future__ import annotations

from pathlib import Path

import pytest

_REPO = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="session")
def study_output_dir() -> Path:
    """`temporary/` of the repository (git-ignored): where a study writes its CSV and markdown."""
    out = _REPO / "temporary"
    out.mkdir(exist_ok=True)
    return out
