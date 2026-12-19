"""config/motor.py: Motor — propellant_mass, burn_time, thrust_curve, nozzle_exit_area,
cg_offset, inertia_contribution (§5.1). `ThrustCurveSpec` is the §5.1 rules' own worked example:
a custom thrust curve is `{"kind": "samples", "t": [...], "F": [...]}` — resolved from a file by
`loaders/` *before* the config is built, never a callable field.
"""

import pytest

from rocket_physics.config.motor import Motor, ThrustCurveSpec
from rocket_physics.errors import ConfigError


def _make_motor(**thrust_curve_overrides: object) -> dict:
    thrust_curve = {"kind": "samples", "t": [0.0, 1.0, 2.0], "F": [100.0, 120.0, 0.0]}
    thrust_curve.update(thrust_curve_overrides)
    return {
        "propellant_mass": 0.5,
        "burn_time": 2.0,
        "thrust_curve": thrust_curve,
        "nozzle_exit_area": 0.001,
        "cg_offset": 0.1,
        "inertia_contribution": 0.0005,
        "propellant_station": 0.7,
    }


def test_a_well_formed_motor_with_sampled_thrust_curve_validates() -> None:
    motor = Motor.model_validate(_make_motor())
    assert motor.thrust_curve.kind == "samples"
    assert motor.thrust_curve.t == [0.0, 1.0, 2.0]


def test_a_named_thrust_curve_validates_too() -> None:
    data = _make_motor()
    data["thrust_curve"] = {"kind": "named", "name": "constant", "params": {"thrust_n": 500.0}}
    motor = Motor.model_validate(data)
    assert motor.thrust_curve.name == "constant"


def test_sampled_thrust_curve_requires_matching_t_and_f_lengths() -> None:
    with pytest.raises(ConfigError):
        Motor.validate(_make_motor(t=[0.0, 1.0], F=[100.0, 120.0, 0.0]))


def test_named_thrust_curve_requires_a_name() -> None:
    with pytest.raises(ConfigError):
        ThrustCurveSpec.validate({"kind": "named"})


def test_motor_round_trips_through_a_plain_dict() -> None:
    motor = Motor.model_validate(_make_motor())
    round_tripped = Motor.model_validate(motor.model_dump())
    assert round_tripped == motor


def test_propellant_station_is_required() -> None:
    # RP-029: x_p for models/mass/centre_of_mass.py -- a required field, not an optional one
    # defaulted away, since every other axial station in the project (e.g. FinSet.station) is
    # mandatory too.
    data = _make_motor()
    del data["propellant_station"]
    with pytest.raises(ConfigError):
        Motor.validate(data)


def test_propellant_station_round_trips() -> None:
    motor = Motor.model_validate(_make_motor())
    assert motor.propellant_station == 0.7
