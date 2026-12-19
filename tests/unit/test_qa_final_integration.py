"""QA of the integrated branch (final integration): checks the deleted RHS-level tests used to make
(hold-down, drag sign on the rail), mixed landings, the wind sign convention and table edges.

Two tests are `xfail(strict=True)`: they pin defects filed in
`dev/docs/qa-report-final-integration.md` (QA-D1, QA-D2). When a defect is fixed the strict xfail
turns into a failure: remove the mark then.
"""

from __future__ import annotations

import copy
import json
import math
import tomllib
from pathlib import Path

import numpy as np
import pytest
from flight_helpers import FlatGravity

from rocket_physics import api
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.dynamics.rail import make_rail_rhs
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.dynamics.translational import ForceSources
from rocket_physics.errors import ConfigError
from rocket_physics.models.wind.profile import ProfileWind, ProfileWindConfig
from rocket_physics.models.wind.uniform import UniformWind, UniformWindConfig
from rocket_physics.simulations.flight import run_flight
from rocket_physics.types.frames import LaunchFrame

G = 9.80665
FRAME = LaunchFrame(earth="flat", latitude=39.0, elevation=160.0)
VERTICAL = rail_direction_ned(90.0, 0.0)
MASS = 5.0


def _rail_rhs(thrust: float, drag: float):
    sources = ForceSources(
        Surroundings(FRAME, FlatGravity()),
        thrust=lambda t: thrust,
        drag=lambda t, altitude, speed: drag,
    )
    return make_rail_rhs(sources, lambda t: 0.25, VERTICAL[np.newaxis, :])


def _state(s: float, s_dot: float) -> np.ndarray:
    return np.array([[s, s_dot, MASS]])


# -- rail RHS: the hold-down and the drag sign, formerly test_rail_rhs_holddown.py ---------------


def test_held_on_the_pad_has_zero_derivative_of_travel_and_speed_and_the_mass_still_burns() -> None:
    dr = _rail_rhs(thrust=0.5 * MASS * G, drag=0.0)(0.0, _state(0.0, 0.0), 0)
    np.testing.assert_array_equal(dr[0, :2], 0.0)
    assert dr[0, 2] == -0.25


def test_not_held_once_thrust_exceeds_weight_or_when_off_the_pad() -> None:
    lifting = _rail_rhs(thrust=2.0 * MASS * G, drag=0.0)(0.0, _state(0.0, 0.0), 0)
    assert lifting[0, 1] == pytest.approx(G)  # (2 m g - m g) / m
    off_pad = _rail_rhs(thrust=0.0, drag=0.0)(0.0, _state(1.0, 0.0), 0)
    assert off_pad[0, 1] == pytest.approx(-G)  # falls back, not held


def test_drag_opposes_the_motion_along_the_rail_in_both_directions() -> None:
    drag = 2.0
    for s_dot, sign in ((10.0, -1.0), (-3.0, +1.0)):
        with_drag = _rail_rhs(thrust=0.0, drag=drag)(0.0, _state(5.0, s_dot), 0)[0, 1]
        without = _rail_rhs(thrust=0.0, drag=0.0)(0.0, _state(5.0, s_dot), 0)[0, 1]
        assert with_drag - without == pytest.approx(sign * drag / MASS)


# -- landings: members that land and members that do not -----------------------------------------


def test_one_member_lands_and_one_does_not_and_the_result_is_strict_json() -> None:
    y0 = np.zeros((2, 7))
    y0[:, 6] = MASS
    y0[0, 5] = -20.0  # thrown up at 20 m/s (Down is negative upward): back at the pad at 4.08 s
    y0[1, 5] = -60.0  # still climbing when the run ends at 8 s
    result = run_flight(
        FRAME,
        y0,
        np.linspace(0.0, 8.0, 801),
        rail_direction=np.tile(VERTICAL, (2, 1)),
        rail_length=None,
        gravity=FlatGravity(),
        thrust=lambda t: 0.0,
        drag=lambda t, altitude, speed: 0.0,
        mass_flow_rate=lambda t: 0.0,
    )
    assert result.landings[0] is not None and result.landings[1] is None
    # The crossing is found by linear interpolation between samples 0.01 s apart (error ~ 3e-6 s).
    assert result.landings[0].time == pytest.approx(2 * 20.0 / G, abs=1e-4)
    assert result.landings[0].speed == pytest.approx(20.0, abs=1e-3)
    assert result.apogee_agl[1] > result.apogee_agl[0]
    payload = json.loads(json.dumps(result.to_dict(), allow_nan=False))
    assert payload["landings"][1] is None
    assert set(payload["landings"][0]) == {"time", "north", "east", "ground_range", "speed"}


# -- wind: sign convention, table ends -----------------------------------------------------------


@pytest.mark.parametrize(
    ("from_deg", "expected_ne"),
    [(0.0, (-5.0, 0.0)), (90.0, (0.0, -5.0)), (180.0, (5.0, 0.0)), (270.0, (0.0, 5.0))],
)
def test_wind_blows_from_the_given_direction_so_the_air_moves_the_other_way(
    from_deg: float, expected_ne: tuple[float, float]
) -> None:
    wind = UniformWind(UniformWindConfig(speed_m_s=5.0, direction_from_deg=from_deg))
    v = wind.velocity(np.array(10.0), np.array(0.0))
    np.testing.assert_allclose(v, [*expected_ne, 0.0], atol=1e-12)


def test_profile_holds_the_end_values_and_interpolates_components_not_angles() -> None:
    wind = ProfileWind(
        ProfileWindConfig(
            heights_m=[0.0, 100.0], speeds_m_s=[10.0, 10.0], directions_from_deg=[350.0, 10.0]
        )
    )
    below, middle, above = (wind.velocity(np.array(h), np.array(0.0)) for h in (-20.0, 50.0, 900.0))
    np.testing.assert_allclose(below, wind.velocity(np.array(0.0), np.array(0.0)))
    np.testing.assert_allclose(above, wind.velocity(np.array(100.0), np.array(0.0)))
    # Through North (speed 10 cos 10 degrees), not through South as an angle average would.
    np.testing.assert_allclose(middle, [-10.0 * math.cos(math.radians(10.0)), 0.0, 0.0], atol=1e-12)


# -- scenario-level rejections --------------------------------------------------------------------


def _scenario() -> dict:
    path = Path(__file__).resolve().parents[1] / "data" / "demo_rocket.toml"
    return tomllib.loads(path.read_text(encoding="utf-8"))


@pytest.mark.parametrize("column", ["heights_m", "speeds_m_s", "directions_from_deg"])
@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_a_profile_table_with_nan_or_inf_in_any_column_is_refused_at_validation(
    column: str, bad: float
) -> None:
    table = {
        "heights_m": [0.0, 100.0],
        "speeds_m_s": [1.0, 2.0],
        "directions_from_deg": [0.0, 90.0],
    }
    table[column] = [table[column][0], bad]
    config = _scenario()
    config["environment"]["wind"] = {"name": "profile", "params": table}
    with pytest.raises(ConfigError):
        api.validate(config)


@pytest.mark.xfail(strict=True, reason="QA-D1: the wind config itself does not refuse NaN/inf")
def test_the_profile_wind_config_refuses_nan_and_inf_itself() -> None:
    with pytest.raises(ValueError):
        ProfileWindConfig(
            heights_m=[0.0, 100.0],
            speeds_m_s=[1.0, float("nan")],
            directions_from_deg=[0.0, 90.0],
        )


@pytest.mark.xfail(
    strict=True, reason="QA-D2: the Mach-dependence probe misses a drag bump between its samples"
)
def test_a_mach_dependent_table_is_refused_with_an_atmosphere_that_has_no_speed_of_sound() -> None:
    config = copy.deepcopy(_scenario())
    config["environment"]["atmosphere"] = {"name": "constant", "params": {"density_kg_m3": 1.2}}
    config["rocket"]["aero"] = {
        "name": "tabulated",
        "params": {
            "mach": [0.0, 0.3, 0.9, 0.95, 1.05, 1.1, 4.0],
            "cx": [0.5, 0.5, 0.5, 0.9, 0.9, 0.5, 0.5],  # a transonic bump: depends on Mach
        },
    }
    with pytest.raises(Exception, match="depends on Mach"):
        api.run_simulation("flight", config)
