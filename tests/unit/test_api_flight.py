"""`api.run_flight_from_scenario`: the public flight entry with a consumer/controller/actuator,
equal to the internal call and needing no model registry from the caller."""

from __future__ import annotations

import inspect
import tomllib
import warnings
from pathlib import Path
from typing import Any

import numpy as np

import rocket_physics.api as api
from rocket_physics.config.scenario import Scenario
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight_from_scenario as internal_run

DATA = Path(__file__).resolve().parent.parent / "data"

IMU = {"sample_rate_hz": 100.0, "noise_enabled": False}


def _avionics_scenario() -> dict[str, Any]:
    data = tomllib.loads((DATA / "demo_rocket.toml").read_text(encoding="utf-8"))
    data["dynamics"] = "6dof"
    data["environment"]["atmosphere"] = {"name": "isa"}
    data["rocket"]["rigid_body"] = {
        "c_mq": -25.0,
        "c_lp": -0.5,
        "normal_force": "table",
        "normal_force_table": {"mach": [0.0, 3.0], "c_n_alpha": [12.0] * 2, "x_cp": [1.0] * 2},
    }
    data["motor"]["propellant_inertia"] = {"roll": 0.0004, "pitch": 0.02}
    data["integration"] = {"max_step": 0.01}
    data["avionics"] = {
        "pad_readings": 100,
        "pad_roll_deg": 90.0,
        "imu": {
            "station": 0.5,
            "accelerometer": {**IMU, "noise_density": 1.5e-3, "bias_std": 0.02},
            "gyro": {**IMU, "noise_density": 1.5e-4, "bias_std": 0.001},
        },
        "barometer": {"sample_rate_hz": 50.0, "noise_enabled": False, "noise_std": 2.0},
    }
    return data


def test_public_signature_has_no_registry() -> None:
    names = list(inspect.signature(api.run_flight_from_scenario).parameters)
    assert names[0] == "config"
    assert "registry" not in names
    assert {"controller", "actuator", "consumer", "flight_duration_s", "n_members"} <= set(names)


def test_matches_the_internal_flight_and_feeds_the_consumer() -> None:
    data = _avionics_scenario()
    seen_api: list[float] = []
    seen_internal: list[float] = []
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        public = api.run_flight_from_scenario(
            data, flight_duration_s=2.0, consumer=lambda e: seen_api.append(e.height)
        )
        internal = internal_run(
            Scenario.validate(data),
            registry,
            flight_duration_s=2.0,
            consumer=lambda e: seen_internal.append(e.height),
        )
    assert public.sensor_log is not None
    assert seen_api and seen_api == seen_internal
    np.testing.assert_array_equal(public.trajectory.t, internal.trajectory.t)
    np.testing.assert_array_equal(public.trajectory.y, internal.trajectory.y)
    assert public.metrics == internal.metrics
