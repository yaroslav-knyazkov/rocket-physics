"""The demos in `examples/` run, print plain ASCII, and say what they promise."""

from __future__ import annotations

import importlib.util
import re
import runpy
import sys
from pathlib import Path
from types import ModuleType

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


# -- the rotating-body demos (DE-D1): shortened through their parameters, since a rotating body
# needs a small step and a full flight takes minutes. -----------------------------------------


def _load(name: str) -> ModuleType:
    spec = importlib.util.spec_from_file_location(name, EXAMPLES / f"{name}.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def test_the_planar_demo_flies_a_planar_and_a_point_mass_rocket(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    apogees = _load("demo_planar").main(duration=6.0, csv_dir=tmp_path)
    assert capsys.readouterr().out.isascii()
    assert set(apogees) == {"planar", "point"}
    assert all(h > 100.0 for h in apogees.values())
    assert (tmp_path / "flight_planar.csv").stat().st_size > 0


def test_the_6dof_demo_flies_with_a_crosswind(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    apogee = _load("demo_6dof").main(duration=6.0, csv_dir=tmp_path)
    assert capsys.readouterr().out.isascii()
    assert apogee > 100.0
    assert (tmp_path / "flight_6dof.csv").stat().st_size > 0


def test_the_ekf_demo_tracks_the_height_through_the_burn(
    capsys: pytest.CaptureFixture[str],
) -> None:
    errors = _load("demo_ekf").main(duration=5.0)
    assert capsys.readouterr().out.isascii()
    assert abs(errors["height_error"]) < 10.0  # only catches a broken loop


def test_the_reduction_demo_predicts_the_apogee_from_burnout(
    capsys: pytest.CaptureFixture[str],
) -> None:
    out = _load("demo_reduction").main(compare=False)
    assert capsys.readouterr().out.isascii()
    assert out["predicted_apogee"] > 700.0 + 500.0  # above the site, well above the burnout height
    assert out["report"].air_velocity_dropped == pytest.approx(0.0, abs=1e-6)
