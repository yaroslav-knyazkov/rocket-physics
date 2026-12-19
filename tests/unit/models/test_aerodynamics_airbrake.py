"""Air brake drag models: the increment `dC_D(M, alpha, ext)` they add to the body drag."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.config.airbrake import Airbrake, AirbrakeDragSelection
from rocket_physics.errors import ConfigError
from rocket_physics.models.aerodynamics.airbrake import (
    AirbrakeDrag,
    ConstantAirbrake,
    ConstantAirbrakeConfig,
    IncrementTableAirbrake,
    IncrementTableAirbrakeConfig,
    LinearizedAirbrake,
    LinearizedAirbrakeConfig,
    TableAirbrake,
    TableAirbrakeConfig,
    flat_plate_slope,
)
from rocket_physics.models.protocols import FlowState
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters

MACH = [0.0, 0.5, 1.0]
SLOPE = [0.2, 0.3, 0.6]


def _flow(mach: object, alpha: object = 0.0) -> FlowState:
    mach = np.asarray(mach, dtype=float)
    return FlowState(
        mach=mach, angle_of_attack=np.broadcast_to(np.asarray(alpha, float), mach.shape)
    )


def _linearized() -> LinearizedAirbrake:
    return LinearizedAirbrake.from_config(LinearizedAirbrakeConfig(mach=MACH, slope=SLOPE))


def _increment_table() -> IncrementTableAirbrake:
    ext = [0.0, 1.0]
    values = [c * e for c in SLOPE for e in ext]  # c(M) ext on the corners of the grid
    return IncrementTableAirbrake(
        IncrementTableAirbrakeConfig(mach=MACH, extension=ext, increment=values)
    )


def _table(c_d0: float = 0.4) -> TableAirbrake:
    ext = [0.0, 0.5, 1.0]
    cd = [c_d0 + c * e for c in SLOPE for e in ext]
    return TableAirbrake(TableAirbrakeConfig(mach=MACH, extension=ext, cd=cd))


def _all_models() -> list[AirbrakeDrag]:
    return [
        ConstantAirbrake(ConstantAirbrakeConfig(delta_cd=0.5)),
        _linearized(),
        _increment_table(),
        _table(),
    ]


def test_a_closed_brake_adds_exactly_nothing() -> None:
    flow = _flow([0.1, 0.7, 1.4])
    for brake in _all_models():
        assert np.array_equal(brake.increment(flow, np.zeros(3)), np.zeros(3))


def test_constant_increment_scales_with_extension_and_is_the_given_number_when_open() -> None:
    brake = ConstantAirbrake(ConstantAirbrakeConfig(delta_cd=0.5))
    flow = _flow([0.2, 0.8])
    assert brake.increment(flow, np.ones(2)) == pytest.approx([0.5, 0.5])
    assert brake.increment(flow, np.full(2, 0.4)) == pytest.approx([0.2, 0.2])
    assert not brake.depends_on_mach


def test_linearized_increment_doubles_with_extension() -> None:
    flow = _flow([0.25, 0.75])
    brake = _linearized()
    one = brake.increment(flow, np.full(2, 0.3))
    two = brake.increment(flow, np.full(2, 0.6))
    assert two == pytest.approx(2 * one)
    assert one == pytest.approx(0.3 * np.array([0.25, 0.45]))  # slope interpolated in Mach
    assert brake.depends_on_mach


def test_tables_sampled_from_a_linear_law_agree_with_linearized_at_and_between_nodes() -> None:
    mach = np.array([0.0, 0.25, 0.5, 0.8, 1.0])
    ext = np.array([0.0, 0.5, 1.0, 0.3, 0.9])
    expected = _linearized().increment(_flow(mach), ext)
    assert _table().increment(_flow(mach), ext) == pytest.approx(expected)
    assert _increment_table().increment(_flow(mach), ext) == pytest.approx(expected)


def test_table_increment_is_the_drag_above_the_closed_brake_and_clamps_outside_its_axes() -> None:
    table = TableAirbrake(
        TableAirbrakeConfig(mach=[0.0, 1.0], extension=[0.0, 1.0], cd=[0.4, 0.8, 0.5, 0.9])
    )
    flow = _flow([-1.0, 5.0])  # clamped to Mach 0 and 1
    assert table.increment(flow, np.array([2.0, 0.0])) == pytest.approx([0.4, 0.0])
    assert table.increment(flow, np.array([1.0, 1.0])) == pytest.approx([0.4, 0.4])


def test_alpha_axis_is_read_at_the_absolute_angle() -> None:
    config = LinearizedAirbrakeConfig(
        mach=[0.0, 1.0], alpha=[0.0, 0.1], slope=[0.2, 0.4, 0.3, 0.5]
    )  # (mach, alpha) with alpha fastest
    brake = LinearizedAirbrake.from_config(config)
    flow = _flow([0.0, 0.0], [0.1, -0.1])
    assert brake.increment(flow, np.ones(2)) == pytest.approx([0.4, 0.4])
    assert brake.increment(_flow([0.0, 1.0], 0.0), np.ones(2)) == pytest.approx([0.2, 0.3])


def test_a_table_of_the_wrong_length_or_with_bad_axes_is_refused() -> None:
    with pytest.raises(ConfigError):
        LinearizedAirbrake.from_config(LinearizedAirbrakeConfig(mach=MACH, slope=[0.1, 0.2]))
    with pytest.raises(ConfigError):
        LinearizedAirbrake.from_config(LinearizedAirbrakeConfig(mach=[0.0, 0.5, 0.5], slope=SLOPE))
    with pytest.raises(ConfigError):
        LinearizedAirbrake.from_config(LinearizedAirbrakeConfig(mach=[0.0], slope=[0.1]))


def test_a_slope_function_may_be_given_directly() -> None:
    brake = LinearizedAirbrake(lambda mach, alpha: 0.5 + 0.0 * mach, depends_on_mach=False)
    assert brake.increment(_flow([0.3]), np.array([0.5])) == pytest.approx([0.25])
    assert not brake.depends_on_mach


def test_flat_plate_slope_is_plate_drag_times_the_area_ratio() -> None:
    assert flat_plate_slope(0.01, 0.02) == pytest.approx(1.28 * 0.5)
    assert flat_plate_slope(0.01, 0.02, plate_cd=2.0) == pytest.approx(1.0)


def test_registry_builds_all_four_drag_models_from_plain_parameters() -> None:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    params = {
        "constant": {"delta_cd": 0.4},
        "linearized": {"mach": MACH, "slope": SLOPE},
        "increment-table": {"mach": [0.0, 1.0], "extension": [0.0, 1.0], "increment": [0, 0, 0, 1]},
        "table": {"mach": [0.0, 1.0], "extension": [0.0, 1.0], "cd": [0.4, 0.5, 0.4, 0.9]},
    }
    for name, values in params.items():
        info = registry.get("airbrake_drag", name)
        brake = info.factory(info.config_model(**values))
        assert isinstance(brake, AirbrakeDrag)
        assert brake.increment(_flow([0.5]), np.array([1.0])).shape == (1,)


def test_airbrake_config_selects_a_drag_model_by_name() -> None:
    spec = Airbrake.validate(
        {"max_rate": 2.0, "drag": {"name": "constant", "params": {"delta_cd": 0.4}}}
    )
    assert isinstance(spec.drag, AirbrakeDragSelection)
    assert (spec.max_extension, spec.drag.family) == (1.0, "airbrake_drag")
    for bad in ({"max_rate": 0.0}, {"max_rate": 1.0, "max_extension": 1.5}):
        with pytest.raises(ConfigError):
            Airbrake.validate({**bad, "drag": {"name": "constant"}})
