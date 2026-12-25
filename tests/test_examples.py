"""The demos in `examples/` run, print plain ASCII, and say what they promise."""

from __future__ import annotations

import re
import runpy
from pathlib import Path

import pytest

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


def _run(name: str, capsys: pytest.CaptureFixture[str]) -> str:
    runpy.run_path(str(EXAMPLES / name), run_name="__main__")
    out = capsys.readouterr().out
    assert out.isascii()
    return out


@pytest.mark.parametrize("name", ["demo_kalman.py", "demo_reaction_wheel.py"])
def test_a_demo_is_short(name: str) -> None:
    assert len((EXAMPLES / name).read_text(encoding="utf-8").splitlines()) <= 60


def test_the_filter_beats_the_raw_barometer(capsys: pytest.CaptureFixture[str]) -> None:
    out = _run("demo_kalman.py", capsys)
    raw, filtered = map(float, re.search(r"raw ([\d.]+) m, filtered ([\d.]+) m", out).groups())
    assert filtered < raw


def test_the_wheels_stop_the_spin_and_keep_the_momentum(capsys: pytest.CaptureFixture[str]) -> None:
    out = _run("demo_reaction_wheel.py", capsys)
    drift = float(re.search(r"momentum check.*relative ([\d.e+-]+)", out).group(1))
    assert drift < 1e-6
    final = re.findall(r"body rate\s+(-?[\d.]+)", out)[-1]
    assert abs(float(final)) < 0.01
