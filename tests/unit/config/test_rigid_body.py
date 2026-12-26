"""DE-A1: rigid-body config -- typed `inertia_dry`, `[rocket.rigid_body]`, motor propellant inertia
(explicit or from grain geometry, exactly one), nozzle station and thrust misalignment. A point
scenario is unchanged; planar/6dof must carry the whole block and the error names what is missing.
"""

import copy
import tomllib
from pathlib import Path

import pytest

from rocket_physics.config.motor import Motor
from rocket_physics.config.rocket import RigidBodySpec
from rocket_physics.config.scenario import Scenario
from rocket_physics.errors import ConfigError

DEMO_ROCKET_TOML = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"

RIGID_BODY = {"c_mq": -25.0, "c_lp": -0.5}
PROPELLANT_INERTIA = {"roll": 0.0004, "pitch": 0.02}
GRAIN = {"length": 0.3, "outer_diameter": 0.06, "core_diameter": 0.02}


def _demo() -> dict:
    return tomllib.loads(DEMO_ROCKET_TOML.read_text(encoding="utf-8"))


def _rigid_scenario(dynamics: str = "6dof") -> dict:
    data = _demo()
    data["dynamics"] = dynamics
    data["rocket"]["rigid_body"] = copy.deepcopy(RIGID_BODY)
    data["motor"]["propellant_inertia"] = copy.deepcopy(PROPELLANT_INERTIA)
    return data


def _error_text(data: dict) -> str:
    with pytest.raises(ConfigError) as info:
        Scenario.validate(data)
    return str(info.value)


def test_a_point_scenario_needs_no_rigid_body_block() -> None:
    scenario = Scenario.validate(_demo())
    assert scenario.rocket.rigid_body is None
    assert scenario.motor.propellant_inertia is None


def test_a_6dof_scenario_with_the_full_block_validates() -> None:
    scenario = Scenario.validate(_rigid_scenario("6dof"))
    assert scenario.rocket.rigid_body.c_mq == -25.0
    assert scenario.rocket.inertia_dry.pitch == 1.5
    assert scenario.motor.propellant_inertia.pitch == 0.02


def test_a_planar_scenario_does_not_need_roll_damping() -> None:
    data = _rigid_scenario("planar")
    del data["rocket"]["rigid_body"]["c_lp"]
    Scenario.validate(data)


def test_a_6dof_scenario_without_roll_damping_names_c_lp() -> None:
    data = _rigid_scenario("6dof")
    del data["rocket"]["rigid_body"]["c_lp"]
    assert "rocket.rigid_body.c_lp" in _error_text(data)


@pytest.mark.parametrize("dynamics", ["planar", "6dof"])
def test_a_missing_rigid_body_block_is_named(dynamics: str) -> None:
    data = _rigid_scenario(dynamics)
    del data["rocket"]["rigid_body"]
    assert "rocket.rigid_body" in _error_text(data)


def test_all_missing_keys_are_listed_together() -> None:
    data = _demo()
    data["dynamics"] = "6dof"
    del data["rocket"]["inertia_dry"]
    message = _error_text(data)
    for key in ("rocket.inertia_dry", "rocket.rigid_body", "motor.propellant_inertia"):
        assert key in message


def test_missing_c_mq_gets_a_how_to_fix_hint() -> None:
    data = _rigid_scenario("planar")
    del data["rocket"]["rigid_body"]["c_mq"]
    assert "How to fix" in _error_text(data)


def test_inertia_dry_is_typed_and_refuses_unknown_axes() -> None:
    data = _demo()
    data["rocket"]["inertia_dry"] = {"roll": 0.01, "pitch": 1.5, "yaw": 1.5, "zz": 1.0}
    _error_text(data)


def test_inertia_dry_needs_all_three_axes_when_given() -> None:
    data = _demo()
    data["rocket"]["inertia_dry"] = {"roll": 0.01, "pitch": 1.5}
    _error_text(data)


def test_inertia_must_be_positive() -> None:
    data = _demo()
    data["rocket"]["inertia_dry"]["pitch"] = 0.0
    _error_text(data)


def test_normal_force_table_is_required_when_selected() -> None:
    with pytest.raises(ConfigError):
        RigidBodySpec.validate({**RIGID_BODY, "normal_force": "table"})


def test_normal_force_table_columns_must_match_in_length() -> None:
    table = {"mach": [0.1, 0.5], "c_n_alpha": [2.0, 2.1], "x_cp": [1.0]}
    with pytest.raises(ConfigError):
        RigidBodySpec.validate({**RIGID_BODY, "normal_force": "table", "normal_force_table": table})


def test_normal_force_table_mach_must_increase() -> None:
    table = {"mach": [0.5, 0.1], "c_n_alpha": [2.0, 2.1], "x_cp": [1.0, 1.0]}
    with pytest.raises(ConfigError):
        RigidBodySpec.validate({**RIGID_BODY, "normal_force": "table", "normal_force_table": table})


def test_a_valid_normal_force_table_is_accepted() -> None:
    table = {"mach": [0.1, 3.0], "c_n_alpha": [2.0, 2.4], "x_cp": [1.0, 1.1]}
    spec = RigidBodySpec.validate(
        {**RIGID_BODY, "normal_force": "table", "normal_force_table": table}
    )
    assert spec.normal_force_table.mach == [0.1, 3.0]


def test_a_table_given_with_buildup_is_refused() -> None:
    table = {"mach": [0.1, 3.0], "c_n_alpha": [2.0, 2.4], "x_cp": [1.0, 1.1]}
    with pytest.raises(ConfigError):
        RigidBodySpec.validate({**RIGID_BODY, "normal_force_table": table})


AXIAL_TABLE = {
    "mach": [0.0, 1.0],
    "alpha_deg": [0.0, 90.0, 180.0],
    "c_a": [[0.5, 0.0, -0.5], [0.6, 0.0, -0.6]],
}


def test_the_axial_source_defaults_to_openrocket() -> None:
    spec = RigidBodySpec.validate(RIGID_BODY)
    assert spec.axial == "openrocket"
    assert spec.axial_table is None


def test_a_valid_axial_table_is_accepted_and_keeps_its_degrees() -> None:
    spec = RigidBodySpec.validate({**RIGID_BODY, "axial": "table", "axial_table": AXIAL_TABLE})
    assert spec.axial_table.alpha_deg == [0.0, 90.0, 180.0]
    assert spec.axial_table.c_a[1][2] == -0.6


def test_the_axial_table_is_required_when_selected() -> None:
    with pytest.raises(ConfigError, match="axial_table"):
        RigidBodySpec.validate({**RIGID_BODY, "axial": "table"})


def test_an_axial_table_given_with_openrocket_is_refused() -> None:
    with pytest.raises(ConfigError, match="axial_table"):
        RigidBodySpec.validate({**RIGID_BODY, "axial_table": AXIAL_TABLE})


@pytest.mark.parametrize(
    ("change", "text"),
    [
        ({"mach": [0.0]}, "two"),
        ({"alpha_deg": [0.0]}, "two"),
        ({"mach": [1.0, 0.0]}, "increasing"),
        ({"alpha_deg": [0.0, 180.0, 90.0]}, "increasing"),
        ({"alpha_deg": [-1.0, 90.0, 180.0]}, "0 and 180"),
        ({"alpha_deg": [0.0, 90.0, 181.0]}, "0 and 180"),
        ({"alpha_deg": [0.0, 90.0, 170.0]}, "span 0 to 180 degrees"),
        ({"alpha_deg": [5.0, 90.0, 180.0]}, "span 0 to 180 degrees"),
        ({"c_a": [[0.5, 0.0, -0.5]]}, "rows"),
        ({"c_a": [[0.5, 0.0], [0.6, 0.0]]}, "columns"),
    ],
)
def test_a_malformed_axial_table_is_refused_with_its_reason(change: dict, text: str) -> None:
    table = {**AXIAL_TABLE, **change}
    with pytest.raises(ConfigError, match=text):
        RigidBodySpec.validate({**RIGID_BODY, "axial": "table", "axial_table": table})


def test_c_l0_defaults_to_no_roll_forcing() -> None:
    assert RigidBodySpec.validate(RIGID_BODY).c_l0 == 0.0


def test_rigid_body_has_no_default_damping() -> None:
    with pytest.raises(ConfigError):
        RigidBodySpec.validate({})


# --- motor -------------------------------------------------------------------------------


def _motor(**extra: object) -> dict:
    return {**_demo()["motor"], **extra}


def test_motor_rejects_both_inertia_sources() -> None:
    with pytest.raises(ConfigError, match="exactly one"):
        Motor.validate(_motor(propellant_inertia=PROPELLANT_INERTIA, grain=GRAIN))


def test_motor_accepts_grain_geometry_alone() -> None:
    motor = Motor.validate(_motor(grain=GRAIN))
    assert motor.grain.core_diameter == 0.02
    assert motor.propellant_inertia is None


def test_grain_core_must_be_smaller_than_outer_diameter() -> None:
    with pytest.raises(ConfigError):
        Motor.validate(_motor(grain={**GRAIN, "core_diameter": 0.06}))


def test_a_scenario_with_grain_instead_of_inertia_validates() -> None:
    data = _rigid_scenario("6dof")
    del data["motor"]["propellant_inertia"]
    data["motor"]["grain"] = copy.deepcopy(GRAIN)
    Scenario.validate(data)


def test_a_scenario_with_neither_inertia_source_says_exactly_one() -> None:
    data = _rigid_scenario("6dof")
    del data["motor"]["propellant_inertia"]
    message = _error_text(data)
    assert "motor.propellant_inertia" in message
    assert "motor.grain" in message


def test_nozzle_station_defaults_to_unset_and_misalignment_to_none() -> None:
    motor = Motor.validate(_motor())
    assert motor.nozzle_station is None
    assert motor.misalignment.angle_deg == 0.0
    assert motor.misalignment.offset_y == 0.0


def test_nozzle_station_and_misalignment_are_read() -> None:
    motor = Motor.validate(
        _motor(
            nozzle_station=1.85,
            misalignment={"angle_deg": 0.2, "azimuth_deg": 90.0, "offset_y": 0.001},
        )
    )
    assert motor.nozzle_station == 1.85
    assert motor.misalignment.azimuth_deg == 90.0


def test_misalignment_refuses_unknown_keys() -> None:
    with pytest.raises(ConfigError):
        Motor.validate(_motor(misalignment={"angel_deg": 0.2}))


def test_rigid_scenario_round_trips() -> None:
    scenario = Scenario.validate(_rigid_scenario("6dof"))
    assert Scenario.model_validate(scenario.model_dump()) == scenario
