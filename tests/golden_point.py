"""The golden point-mass flights: a few representative scenarios whose arrays were captured from
the code *before* the layout-driven march and the `Dynamics` seam (DE-T0), saved in
`tests/data/golden_point.npz`. `tests/unit/simulations/test_golden_point.py` demands that today's
code reproduces them with `np.array_equal`, so the refactor and every later model stay bit-identical
for the point mass.

Run `python tests/golden_point.py` only to re-capture on purpose (the point mass changed by
design); the file then needs a reason in the commit message.
"""

from __future__ import annotations

import tomllib
from collections.abc import Callable
from pathlib import Path

import numpy as np

import rocket_physics.api as api
from rocket_physics.config.recovery import Parachute
from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.models.atmosphere.constant import ConstantAtmosphere, ConstantAtmosphereConfig
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight, run_flight_from_scenario
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.results import SimulationResult

ROOT = Path(__file__).resolve().parent
DEMO = ROOT.parent / "examples" / "demo_rocket.toml"
GOLDEN = ROOT / "data" / "golden_point.npz"


def _registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


def _demo(**integration: float) -> dict:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["integration"].update({"max_step": 0.05, **integration})
    return data


def _fly(data: dict) -> SimulationResult:
    return run_flight_from_scenario(Scenario.validate(data), _registry())


def demo_full() -> SimulationResult:
    """Rail, ISA, wind profile, tabulated drag, drogue at apogee + main at a height."""
    return _fly(_demo())


def demo_no_chute_wind() -> SimulationResult:
    """Wind and rail but no recovery: ballistic fall to the ground."""
    data = _demo()
    data.pop("recovery")
    return _fly(data)


def demo_still_vertical() -> SimulationResult:
    """No wind, vertical rail, no recovery."""
    data = _demo()
    data.pop("recovery")
    data["site"]["rail_elevation"] = 90.0
    data["environment"]["wind"] = {"name": "zero"}
    return _fly(data)


def demo_air_brake() -> SimulationResult:
    """The control loop with an air-brake actuator (an axial extra force)."""
    data = _demo(duration=40.0)
    data.pop("recovery")
    data["site"]["rail_elevation"] = 90.0
    data["environment"]["wind"] = {"name": "zero"}
    data["airbrake"] = {
        "max_rate": 2.0,
        "drag": {
            "name": "linearized",
            "params": {"mach": [0.0, 0.6, 0.9], "slope": [0.35, 0.40, 0.55]},
        },
    }
    data["control"].update(
        {
            "law": "airbrake-target-apogee",
            "sample_rate_hz": 20.0,
            "gains": {"target_apogee": 1950.0},
        }
    )
    return _fly(data)


def monte_carlo_member() -> SimulationResult:
    """Member 1 of the demo's dispersion study."""
    sample = api.monte_carlo_sample(_demo(), 1)
    return run_flight_from_scenario(sample, _registry())


def raw_chute_no_rail() -> SimulationResult:
    """`run_flight` directly: free start, constant atmosphere, steady wind, drogue then a main at
    a height."""
    n = 2
    y0 = np.zeros((n, 7))
    y0[:, 2] = -1500.0
    y0[:, 3:6] = [[40.0, 0.0, -80.0], [0.0, 25.0, -60.0]]
    y0[:, 6] = 25.0
    chutes = (
        Parachute(drag_coefficient=1.0, area=0.3, open_at="apogee", delay=1.0),
        Parachute(drag_coefficient=1.0, area=2.0, open_at="height", height=300.0),
    )
    from flight_helpers import FlatGravity  # tests/ is on the path

    return run_flight(
        LaunchFrame(earth="flat", latitude=39.0, elevation=100.0),
        y0,
        np.linspace(0.0, 400.0, 4001),
        rail_direction=np.tile(rail_direction_ned(90.0, 0.0), (n, 1)),
        rail_length=None,
        gravity=FlatGravity(),
        thrust=lambda t: 0.0,
        drag=lambda t, h, v: 0.5 * 1.2 * 0.01 * np.asarray(v) ** 2,
        mass_flow_rate=lambda t: 0.0,
        air_velocity=lambda t, pos: np.broadcast_to(np.array([3.0, -2.0, 0.0]), pos.shape).copy(),
        parachutes=chutes,
        atmosphere=ConstantAtmosphere(ConstantAtmosphereConfig(density_kg_m3=1.2)),
    )


def rail_friction_thrust() -> SimulationResult:
    """A tilted rail with friction and a burn that ends: rail exit, burnout, coast to the ground."""
    from flight_helpers import FlatGravity

    n = 2
    y0 = np.zeros((n, 7))
    y0[:, 6] = 6.0
    return run_flight(
        LaunchFrame(earth="flat", latitude=39.0, elevation=0.0),
        y0,
        np.linspace(0.0, 60.0, 3001),
        rail_direction=np.tile(rail_direction_ned(84.0, 30.0), (n, 1)),
        rail_length=2.0,
        gravity=FlatGravity(),
        thrust=lambda t: 220.0 if t < 3.0 else 0.0,
        drag=lambda t, h, v: 0.3 * np.asarray(v) ** 2 * 1e-2,
        mass_flow_rate=lambda t: 0.1 if t < 3.0 else 0.0,
        rail_friction=0.2,
        burnout_time=3.0,
    )


SCENARIOS: dict[str, Callable[[], SimulationResult]] = {
    "demo_full": demo_full,
    "demo_no_chute_wind": demo_no_chute_wind,
    "demo_still_vertical": demo_still_vertical,
    "demo_air_brake": demo_air_brake,
    "monte_carlo_member": monte_carlo_member,
    "raw_chute_no_rail": raw_chute_no_rail,
    "rail_friction_thrust": rail_friction_thrust,
}


def arrays_of(result: SimulationResult) -> dict[str, np.ndarray]:
    """What the golden compares: time, state, every aux log, the event times and the landing."""
    trajectory = result.trajectory
    out = {"t": trajectory.t, "y": trajectory.y}
    out.update({f"aux_{name}": array for name, array in trajectory.aux.items()})
    events = result.events.events
    out["event_time"] = np.array([e.time for e in events])
    out["event_kind"] = np.array([e.kind for e in events])
    return out


def capture() -> None:
    payload: dict[str, np.ndarray] = {}
    for name, build in SCENARIOS.items():
        for key, array in arrays_of(build()).items():
            payload[f"{name}/{key}"] = array
    np.savez_compressed(GOLDEN, **payload)  # type: ignore[arg-type]


if __name__ == "__main__":
    capture()
    print(f"wrote {GOLDEN} ({GOLDEN.stat().st_size} bytes)")
