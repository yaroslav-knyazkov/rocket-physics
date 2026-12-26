"""QA: whole flights of the dedicated planar RHS against `Planar(..., reference=True)` in the cases
the developer's flights do not reach: a start in the middle of a flight from `reduce()` (a plane
that is not the rail's, `t0 != 0`, burnout inside the run, `stop_at="apogee"`), an ensemble with
a canopy opening at different times, an actuator with a force and a moment, the avionics loop with
a consumer, and a Monte Carlo study. TEST-ONLY numbers."""

from __future__ import annotations

import tomllib
import warnings
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from flight_helpers import FlatGravity
from planar_edge_helpers import models, state_row

from rocket_physics.actuators.interface import Loads
from rocket_physics.config.recovery import Parachute
from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.attitude import quat_from_matrix
from rocket_physics.dynamics.forces import drag_force
from rocket_physics.dynamics.models import Planar
from rocket_physics.dynamics.rail import rail_plane_normal
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight, run_flight_from_scenario
from rocket_physics.simulations.monte_carlo import run_monte_carlo
from rocket_physics.simulations.reduction import METHODS, reduce
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.results import SimulationResult

FRAME = LaunchFrame(earth="flat", latitude=39.0, elevation=0.0)
RTOL = 1e-9
ORIGINAL_INIT = Planar.__init__
DEMO = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"


@pytest.fixture
def switch(monkeypatch: pytest.MonkeyPatch):  # type: ignore[no-untyped-def]
    """`switch(True)`: every `Planar` made from now on is the reference."""

    def set_reference(flag: bool) -> None:
        def init(self: Planar, rigid: Any, normal: np.ndarray, *, reference: bool = False) -> None:
            ORIGINAL_INIT(self, rigid, normal, reference=flag)

        monkeypatch.setattr(Planar, "__init__", init)

    return set_reference


def _same(a: SimulationResult, b: SimulationResult) -> None:
    np.testing.assert_array_equal(a.trajectory.t, b.trajectory.t)
    scale = np.maximum(np.abs(a.trajectory.y).max(axis=(0, 1), keepdims=True), 1e-9)
    assert (np.abs(a.trajectory.y - b.trajectory.y) / scale).max() < RTOL
    assert [(e.kind, e.index) for e in a.events.events] == [
        (e.kind, e.index) for e in b.events.events
    ]
    np.testing.assert_allclose(
        [e.time for e in a.events.events], [e.time for e in b.events.events], rtol=RTOL
    )
    assert a.metrics.keys() == b.metrics.keys()
    for key in a.metrics:
        assert b.metrics[key] == pytest.approx(a.metrics[key], rel=RTOL, abs=1e-9)


# -- a start in the middle of a flight --------------------------------------------------------


def _burn(t: Any) -> Any:
    return np.where(np.asarray(t) < 2.5, 100.0, 0.0)


def _flow(t: Any) -> Any:
    return np.where(np.asarray(t) < 2.5, 0.2, 0.0)


def _mid_flight(method: str, state: np.ndarray, wind: Any, t0: float, **extra: Any):  # type: ignore[no-untyped-def]
    start = reduce(state, wind, method, frame=FRAME, rail_azimuth_deg=10.0, t=t0)  # type: ignore[arg-type]
    atmosphere = Isa(IsaConfig())

    def drag_in_air(air_state, speed):  # type: ignore[no-untyped-def]
        return drag_force(
            density=air_state.density,
            speed=speed,
            reference_area=0.02,
            drag_coefficient=0.3 + 0.1 * speed / air_state.speed_of_sound,
        )

    grid = t0 + np.arange(0.0, 60.0 + 1e-9, 0.01)
    return run_flight(
        FRAME,
        start.y0,
        grid,
        rail_direction=np.array([[0.0, 0.0, -1.0]]),
        rail_length=None,
        gravity=FlatGravity(),
        thrust=_burn,
        drag=lambda t, h, v: 0.0,
        mass_flow_rate=_flow,
        air_velocity=start.air_velocity(FRAME),
        atmosphere=atmosphere,
        drag_in_air=drag_in_air,
        dynamics=start.dynamics(models(**extra)),
        stop_at="apogee",
        burnout_time=2.5,
    )


@pytest.mark.parametrize("method", METHODS)
def test_a_mid_flight_start_from_reduce_with_a_late_t0_and_a_burnout_inside(
    method: str,
    switch,  # type: ignore[no-untyped-def]
) -> None:
    # 10 degrees off the rail's azimuth, a yaw rate and a sideslip: nothing lines up
    x_b = np.array([0.35, 0.45, -0.82])
    x_b /= np.linalg.norm(x_b)
    y_b = np.cross([0.0, 0.0, 1.0], x_b)
    y_b /= np.linalg.norm(y_b)
    state = state_row((5.0, -3.0, -250.0), (30.0, 40.0, -120.0), 5.15, x_b, y_b, (0.4, 0.1, -0.2))
    wind = np.array([3.0, -4.0, 0.0])
    results = []
    for flag in (True, False):
        switch(flag)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            results.append(_mid_flight(method, state, wind, t0=2.1))
    slow, fast = results
    assert slow.trajectory.t[0] == pytest.approx(2.1)
    assert any(e.kind == "burnout" for e in slow.events.events)
    _same(slow, fast)


def test_a_mid_flight_start_with_an_actuator_force_and_moment(switch) -> None:  # type: ignore[no-untyped-def]
    def fins(context):  # type: ignore[no-untyped-def]
        n = context.mass.shape[0]
        force = np.tile([2.0, -1.0, 0.5], (n, 1)) * context.flow.alpha_t[:, np.newaxis]
        moment = np.tile([0.3, -4.0, 0.2], (n, 1)) * context.flow.alpha_t[:, np.newaxis]
        return Loads(force=force, moment=moment)

    x_b = np.array([0.5, 0.2, -0.84])
    x_b /= np.linalg.norm(x_b)
    y_b = np.cross([0.0, 0.0, 1.0], x_b)
    y_b /= np.linalg.norm(y_b)
    state = state_row((0.0, 0.0, -300.0), (25.0, 20.0, -90.0), 5.2, x_b, y_b, (0.0, 0.2, 0.0))
    results = []
    for flag in (True, False):
        switch(flag)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            results.append(_mid_flight("air-relative", state, None, 1.0, actuators={"fins": fins}))
    _same(*results)


# -- an ensemble with a canopy opening at different times ------------------------------------


def test_an_ensemble_with_members_opening_their_canopies_at_different_times(switch) -> None:  # type: ignore[no-untyped-def]
    normal = rail_plane_normal(60.0)
    e_h = np.array([normal[1], -normal[0], 0.0])
    down = np.array([0.0, 0.0, 1.0])
    rows = []
    for k, (pitch, speed, mass) in enumerate(
        [(0.3, 60.0, 5.3), (0.9, 90.0, 5.1), (-0.5, 40.0, 5.5)]
    ):
        x_b = np.cos(pitch) * e_h - np.sin(pitch) * down
        z_b = np.sin(pitch) * e_h + np.cos(pitch) * down
        row = np.zeros(14)
        row[0:3] = (0.0, 0.0, -100.0 - 50.0 * k)
        row[3:6] = speed * (0.3 * e_h - 0.9 * down)
        row[6] = mass
        row[7:11] = quat_from_matrix(np.stack([x_b, normal, z_b], axis=-1))
        row[12] = 0.1 * k
        rows.append(row)
    y0 = np.stack(rows)
    atmosphere = Isa(IsaConfig())

    def drag_in_air(air_state, speed):  # type: ignore[no-untyped-def]
        return drag_force(
            density=air_state.density,
            speed=speed,
            reference_area=0.02,
            drag_coefficient=0.3 + 0.1 * speed / air_state.speed_of_sound,
        )

    results = []
    for flag in (True, False):
        switch(flag)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            results.append(
                run_flight(
                    FRAME,
                    y0,
                    np.arange(0.0, 90.0 + 1e-9, 0.01),
                    rail_direction=np.tile([0.0, 0.0, -1.0], (3, 1)),
                    rail_length=None,
                    gravity=FlatGravity(),
                    thrust=_burn,
                    drag=lambda t, h, v: 0.0,
                    mass_flow_rate=_flow,
                    atmosphere=atmosphere,
                    drag_in_air=drag_in_air,
                    parachutes=[
                        Parachute(drag_coefficient=1.5, area=0.6, open_at="apogee", delay=0.3)
                    ],
                    dynamics=Planar(models(), normal),
                )
            )
    slow, fast = results
    assert slow.trajectory.y.shape[0] == 3
    opened = [e.time for e in slow.events.events if e.kind == "parachute_open"]
    assert len(set(np.round(opened, 3))) > 1, "the members must open at different times"
    _same(slow, fast)


# -- the avionics loop and Monte Carlo --------------------------------------------------------


def _scenario(dynamics: str = "planar") -> dict[str, Any]:
    import importlib.util

    path = Path(__file__).with_name("test_avionics.py")  # the loop's own test data
    spec = importlib.util.spec_from_file_location("avionics_data_for_qa", path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.scenario_data(
        dynamics, module.sensors(True, consumer_rate_hz=10.0, consumer_start=0.5)
    )


def _registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


class _Fins:
    makes_moment = True
    max_step = None

    def __init__(self) -> None:
        self.commands: list[tuple[float, Any]] = []

    def command(self, t: float, value: Any) -> None:
        self.commands.append((t, value))

    def reset(self) -> None:
        self.commands.clear()

    def initial_state(self, vehicle: Any) -> np.ndarray:
        return np.zeros((*np.shape(vehicle.velocity_air)[:-1], 0))

    def state_rate(self, vehicle: Any, state: np.ndarray) -> np.ndarray:
        return np.zeros_like(state)

    def loads(self, vehicle: Any, state: np.ndarray) -> Loads:
        zero = np.zeros(np.shape(vehicle.velocity_air))
        moment = zero.copy()
        moment[..., 1] = 0.5 * state.sum(axis=-1) if state.size else 0.0
        return Loads(force=zero, moment=moment)


def test_the_avionics_loop_with_a_consumer_and_an_actuator_is_the_reference_flight(switch) -> None:  # type: ignore[no-untyped-def]
    out = []
    for flag in (True, False):
        switch(flag)
        actuator = _Fins()
        seen: list[Any] = []

        def consumer(estimate):  # type: ignore[no-untyped-def]
            seen.append(estimate)
            return None if estimate.time < 1.0 else float(np.sin(estimate.time))

        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            result = run_flight_from_scenario(
                Scenario.validate(_scenario()),
                _registry(),
                flight_duration_s=6.0,  # type: ignore[arg-type]
                consumer=consumer,
                actuator=actuator,
            )
        out.append((result, seen, actuator.commands))
    (slow, seen_a, cmd_a), (fast, seen_b, cmd_b) = out
    _same(slow, fast)
    assert len(seen_a) == len(seen_b) > 5
    assert [c[0] for c in cmd_a] == pytest.approx([c[0] for c in cmd_b])
    assert len(cmd_a) > 0
    assert slow.sensor_log is not None and fast.sensor_log is not None
    assert dict(slow.sensor_log.rejected) == dict(fast.sensor_log.rejected)
    assert dict(slow.sensor_log.skipped) == dict(fast.sensor_log.skipped)
    for name in slow.sensor_log.series:
        np.testing.assert_allclose(
            fast.sensor_log.series[name].truth,
            slow.sensor_log.series[name].truth,
            rtol=1e-8,
            atol=1e-8,
        )
        np.testing.assert_allclose(
            fast.sensor_log.series[name].measured,
            slow.sensor_log.series[name].measured,
            rtol=1e-6,
            atol=1e-6,
        )


def test_monte_carlo_members_are_the_reference_members(switch) -> None:  # type: ignore[no-untyped-def]
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["dynamics"] = "planar"
    data["rocket"]["rigid_body"] = {
        "c_mq": -25.0,
        "normal_force": "table",
        "normal_force_table": {"mach": [0.0, 3.0], "c_n_alpha": [12.0] * 2, "x_cp": [1.0] * 2},
    }
    data["motor"]["propellant_inertia"] = {"roll": 0.0004, "pitch": 0.02}
    data["integration"]["max_step"] = 0.02
    data["integration"]["duration"] = 8.0
    data["environment"]["wind"] = {
        "name": "uniform",
        "params": {"speed_m_s": 8.0, "direction_from_deg": 70.0},
    }
    data["dispersion"] = {
        "fields": {
            "rocket.dry_mass": {"normal": [5.0, 0.2]},
            "site.rail_elevation": {"uniform": [82.0, 88.0]},
        }
    }
    studies = []
    for flag in (True, False):
        switch(flag)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            studies.append(run_monte_carlo(Scenario.validate(data), _registry(), samples=3))
    slow, fast = studies
    assert not slow.failed and not fast.failed
    assert slow.metrics.keys() == fast.metrics.keys()
    for key in slow.metrics:
        np.testing.assert_allclose(fast.metrics[key], slow.metrics[key], rtol=1e-8, equal_nan=True)
