"""DE-B2: the three flight models on the same rocket (architecture-dof-ekf §13.4). The demo
scenario becomes a planar / 6DOF one with TEST-ONLY rigid-body numbers (a stiff, well-damped,
stable rocket); nothing here is data of a real rocket. The demo rail points East, so the plane is
the East-Down plane and its normal is North."""

from __future__ import annotations

import math
import tomllib
import warnings
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.attitude import rotation_matrix
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight_from_scenario
from rocket_physics.types.results import SimulationResult

DEMO = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"

#: TEST-ONLY: damping derivative and normal-force slope (CP 0.4 m behind the CG).
C_MQ = -25.0
C_N_ALPHA = 12.0
X_CP = 1.0

HEADWIND = {"name": "uniform", "params": {"speed_m_s": 8.0, "direction_from_deg": 90.0}}
TAILWIND = {"name": "uniform", "params": {"speed_m_s": 8.0, "direction_from_deg": 270.0}}


def _data(
    dynamics: str,
    *,
    wind: dict[str, Any] | None = None,
    elevation: float | None = None,
    stiffness: float = 1.0,
    max_step: float | None = None,
    thrust_scale: float = 1.0,
) -> dict[str, Any]:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["dynamics"] = dynamics
    if wind is not None:
        data["environment"]["wind"] = wind
    if elevation is not None:
        data["site"]["rail_elevation"] = elevation
    if max_step is not None:
        data["integration"]["max_step"] = max_step
    if thrust_scale != 1.0:
        data["motor"]["thrust_curve"]["F"] = [
            thrust_scale * f for f in data["motor"]["thrust_curve"]["F"]
        ]
    if dynamics != "point":
        data["rocket"]["rigid_body"] = {
            "c_mq": C_MQ,
            "c_lp": -0.5,
            "normal_force": "table",
            "normal_force_table": {
                "mach": [0.0, 3.0],
                "c_n_alpha": [C_N_ALPHA * stiffness] * 2,
                "x_cp": [X_CP, X_CP],
            },
        }
        data["motor"]["propellant_inertia"] = {"roll": 0.0004, "pitch": 0.02}
    return data


def _run(data: dict[str, Any], duration: float) -> SimulationResult:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")  # a rocket falling back nose-up warns; not what is tested
        return run_flight_from_scenario(
            Scenario.validate(data), registry, flight_duration_s=duration
        )


def test_a_vertical_flight_without_wind_has_the_same_apogee_in_all_three_models() -> None:
    """The angle of attack stays 0 on a vertical rail with no wind, so the lifting model and the
    attitude play no part (planar is covered against the point mass in `test_flight_planar`)."""
    point = _run(_data("point", elevation=90.0), 15.0)
    sixdof = _run(_data("6dof", elevation=90.0), 15.0)
    assert sixdof.metrics["apogee"] == pytest.approx(point.metrics["apogee"], rel=1e-9)
    assert sixdof.metrics["apogee_time"] == pytest.approx(point.metrics["apogee_time"], abs=1e-9)
    climbing = sixdof.trajectory.t <= sixdof.metrics["apogee_time"]
    assert np.max(sixdof.trajectory.aux["alpha_total"][0, climbing]) < 1e-9
    # and the horizontal drift is nil
    np.testing.assert_allclose(sixdof.trajectory.y[0, climbing, 0:2], 0.0, atol=1e-9)


@pytest.mark.parametrize("wind", [HEADWIND, TAILWIND], ids=["headwind", "tailwind"])
def test_6dof_with_wind_in_the_plane_is_the_planar_flight(wind: dict[str, Any]) -> None:
    """Wind along the rail's azimuth lies in the plane: nothing leaves it, so the full Euler
    equation and the constrained one give the same flight (the rows are 1e-9 relative)."""
    planar = _run(_data("planar", wind=wind), 6.0)
    sixdof = _run(_data("6dof", wind=wind), 6.0)
    a, b = sixdof.trajectory.y, planar.trajectory.y
    # q and -q are the same attitude, so the quaternion columns are compared as rotations
    np.testing.assert_allclose(
        rotation_matrix(a[0, :, 7:11]), rotation_matrix(b[0, :, 7:11]), atol=1e-9
    )
    keep = [c for c in range(a.shape[-1]) if not 7 <= c < 11]
    np.testing.assert_allclose(a[..., keep], b[..., keep], rtol=1e-9, atol=1e-8)
    assert sixdof.metrics["apogee"] == pytest.approx(planar.metrics["apogee"], rel=1e-10)
    # the flight really turned into the wind: the test is not a straight vertical climb
    assert np.max(planar.trajectory.aux["alpha_total"][0]) > math.radians(0.5)


def _position_under_power(dynamics: str, wind: dict[str, Any], stiffness: float = 1.0):
    """Position 3 s into a strong-thrust flight (a flip at apogee leaves the small-angle
    aerodynamics): the same measure as `test_flight_planar`'s weathercock check."""
    data = _data(
        dynamics,
        wind=wind,
        elevation=88.0,
        max_step=0.01 / math.sqrt(stiffness),
        stiffness=stiffness,
        thrust_scale=3.0,
    )
    return _run(data, 3.0).trajectory.y[0, -1, 0:3]


@pytest.mark.validation
def test_a_stiffer_6dof_rocket_follows_a_crosswind_more_like_a_point_mass() -> None:
    """Weathercock limit out of the plane, which only 6DOF can represent: the point mass turns
    into the wind at once, the 6DOF body in a time that goes as `1/sqrt(C_Na)`. Apogee is not a
    monotone measure here (de-a4-notes.md), the position under power is."""
    crosswind = {"name": "uniform", "params": {"speed_m_s": 4.0, "direction_from_deg": 0.0}}
    point = _position_under_power("point", crosswind)
    errors = [
        np.linalg.norm(_position_under_power("6dof", crosswind, k) - point)
        for k in (1.0, 4.0, 16.0)
    ]
    assert errors[0] > errors[1] > errors[2]
    assert errors[2] < 0.6 * errors[0]


def test_the_planar_and_6dof_weathercock_limits_agree_for_a_wind_in_the_plane() -> None:
    wind = {"name": "uniform", "params": {"speed_m_s": 4.0, "direction_from_deg": 90.0}}
    planar = _position_under_power("planar", wind, 4.0)
    sixdof = _position_under_power("6dof", wind, 4.0)
    np.testing.assert_allclose(sixdof, planar, rtol=1e-9, atol=1e-8)
