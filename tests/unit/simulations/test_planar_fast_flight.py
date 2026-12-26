"""The dedicated planar right-hand side against the plane-locked 6DOF reference over whole
flights (same RK4, same events, same steps): the state history agrees to 1e-9 relative, the
events and the output grid are identical. TEST-ONLY rigid-body numbers, as in `test_flight_planar`.
Axes are North, East, Down; the demo rail points East, so the plane's normal is along North."""

from __future__ import annotations

import copy
import time
import tomllib
import warnings
from pathlib import Path
from typing import Any

import numpy as np
import pytest

import rocket_physics.simulations.scenario_models as scenario_models
from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.models import Planar
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight_from_scenario

DEMO = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"
HEADWIND = {"name": "uniform", "params": {"speed_m_s": 8.0, "direction_from_deg": 90.0}}
CROSSWIND = {"name": "uniform", "params": {"speed_m_s": 6.0, "direction_from_deg": 0.0}}
RTOL = 1e-9


def _data(
    *, wind: dict[str, Any] | None = None, max_step: float | None = None, x_cp: float = 1.0
) -> dict[str, Any]:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["dynamics"] = "planar"
    if wind is not None:
        data["environment"]["wind"] = wind
    if max_step is not None:
        data["integration"]["max_step"] = max_step
    data["rocket"]["rigid_body"] = {
        "c_mq": -25.0,
        "normal_force": "table",
        "normal_force_table": {"mach": [0.0, 3.0], "c_n_alpha": [12.0, 12.0], "x_cp": [x_cp, x_cp]},
    }
    data["motor"]["propellant_inertia"] = {"roll": 0.0004, "pitch": 0.02}
    return data


def _fly(
    data: dict[str, Any], duration: float, monkeypatch: pytest.MonkeyPatch, *, reference: bool
):  # type: ignore[no-untyped-def]
    monkeypatch.setattr(
        scenario_models,
        "Planar",
        lambda rigid, normal: Planar(rigid, normal, reference=reference),
    )
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")  # the tail-first and static-stability warnings
        return run_flight_from_scenario(
            Scenario.validate(data),
            registry,
            flight_duration_s=duration,  # type: ignore[arg-type]
        )


def _assert_same_flight(data: dict[str, Any], duration: float, mp: pytest.MonkeyPatch) -> None:
    slow = _fly(data, duration, mp, reference=True)
    fast = _fly(data, duration, mp, reference=False)
    a, b = slow.trajectory, fast.trajectory
    np.testing.assert_array_equal(a.t, b.t)
    scale = np.maximum(np.abs(a.y).max(axis=1, keepdims=True), 1e-12)
    assert (np.abs(a.y - b.y) / scale).max() < RTOL
    assert [(e.kind, e.index) for e in slow.events.events] == [
        (e.kind, e.index) for e in fast.events.events
    ]
    np.testing.assert_allclose(
        [e.time for e in slow.events.events], [e.time for e in fast.events.events], rtol=RTOL
    )
    for name in ("alpha", "mach", "x_cg", "x_cp", "static_margin", "pitch_moment", "pitch_rate"):
        np.testing.assert_allclose(
            a.aux[name], b.aux[name], rtol=1e-8, atol=1e-8 * np.nanmax(np.abs(a.aux[name])) + 1e-30
        )
    np.testing.assert_allclose(
        a.aux["crosswind_dropped"], b.aux["crosswind_dropped"], atol=1e-12, rtol=1e-12
    )


def test_a_flight_in_a_headwind_is_the_reference_flight(monkeypatch: pytest.MonkeyPatch) -> None:
    _assert_same_flight(_data(wind=HEADWIND), 12.0, monkeypatch)


def test_a_crosswind_dropped_by_the_plane_is_dropped_the_same(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _assert_same_flight(_data(wind=CROSSWIND), 8.0, monkeypatch)


def test_a_flight_with_a_canopy_to_the_ground_is_the_reference_flight(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    data = copy.deepcopy(_data(wind=HEADWIND))
    data["recovery"] = {"parachutes": [{"drag_coefficient": 1.5, "area": 0.5}]}
    _assert_same_flight(data, 40.0, monkeypatch)


def test_a_statically_unstable_rocket_is_the_reference_flight(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _assert_same_flight(_data(x_cp=0.3, max_step=0.002), 2.0, monkeypatch)


@pytest.mark.perf
def test_the_dedicated_planar_step_is_at_least_three_times_cheaper(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    data = _data(wind=HEADWIND)
    cost = {}
    for reference in (True, False):
        start = time.process_time()
        _fly(data, 12.0, monkeypatch, reference=reference)
        cost[reference] = time.process_time() - start
    assert cost[True] / cost[False] >= 3.0
