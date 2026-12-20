"""Optional motor features of a scenario: thrust corrected for ambient pressure, and propellant use
that follows the thrust curve."""

from __future__ import annotations

import tomllib
from pathlib import Path

import numpy as np
import pytest
from scipy.integrate import quad
from scipy.optimize import brentq

from rocket_physics.config.scenario import Scenario
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight_from_scenario
from rocket_physics.simulations.scenario_models import resolve_scenario_models

DEMO = Path(__file__).resolve().parents[2] / "data" / "demo_rocket.toml"
ISA = Isa(IsaConfig())


def _registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


def _scenario(**motor: object) -> Scenario:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["motor"].update(motor)
    data["environment"]["atmosphere"] = {"name": "isa"}
    return Scenario.validate(data)


def _pressure(altitude: float) -> float:
    pressure = ISA.state(np.array([altitude])).ambient_pressure
    assert pressure is not None
    return float(pressure[0])


# -- F2: pressure-corrected thrust ---------------------------------------------------------------


def test_thrust_at_the_reference_pressure_is_the_plain_curve() -> None:
    models = resolve_scenario_models(_scenario(reference_pressure=_pressure(0.0)), _registry())
    assert models.thrust_at_altitude is not None
    for t in (0.0, 0.7, 1.9):
        assert models.thrust_at_altitude(t, np.array([0.0]))[0] == pytest.approx(
            models.thrust(t), rel=1e-12
        )


def test_thrust_at_altitude_gains_the_exit_area_times_the_pressure_drop() -> None:
    p_ref = _pressure(0.0)
    scenario = _scenario(reference_pressure=p_ref)
    models = resolve_scenario_models(scenario, _registry())
    assert models.thrust_at_altitude is not None
    area = scenario.motor.nozzle_exit_area
    extra = models.thrust_at_altitude(1.0, np.array([5000.0])) - models.thrust(1.0)
    assert extra == pytest.approx(area * (p_ref - _pressure(5000.0)), rel=1e-12)


def test_the_correction_is_zero_after_burnout() -> None:
    models = resolve_scenario_models(_scenario(reference_pressure=101325.0), _registry())
    assert models.thrust_at_altitude is not None
    assert models.thrust_at_altitude(2.5, np.array([5000.0])) == 0.0


def test_without_a_reference_pressure_nothing_changes() -> None:
    assert resolve_scenario_models(_scenario(), _registry()).thrust_at_altitude is None


def test_a_higher_reference_pressure_means_a_higher_flight() -> None:
    plain = run_flight_from_scenario(_scenario(), _registry())
    corrected = run_flight_from_scenario(_scenario(reference_pressure=101325.0), _registry())
    assert corrected.apogee_agl[0] > plain.apogee_agl[0]


def test_an_atmosphere_without_pressure_is_refused() -> None:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["motor"]["reference_pressure"] = 101325.0
    data["environment"]["atmosphere"] = {"name": "constant", "params": {"density_kg_m3": 1.2}}
    with pytest.raises((ConfigError, ModelError), match="pressure"):
        resolve_scenario_models(Scenario.validate(data), _registry())


# -- F3: propellant use from the curve -----------------------------------------------------------


def _burnt(models, t: float) -> float:
    return quad(
        lambda s: float(models.mass_flow_rate(s)), 0.0, t, points=[0.5, 1.0, 1.5], limit=200
    )[0]


def test_burnout_mass_equals_dry_mass_with_the_curve_option() -> None:
    scenario = _scenario(propellant_use="thrust-curve")
    models = resolve_scenario_models(scenario, _registry())
    assert _burnt(models, scenario.motor.burn_time) == pytest.approx(
        scenario.motor.propellant_mass, rel=1e-9
    )
    assert float(models.mass_flow_rate(scenario.motor.burn_time + 0.1)) == 0.0


def test_half_the_impulse_burns_half_the_propellant() -> None:
    scenario = _scenario(propellant_use="thrust-curve")
    models = resolve_scenario_models(scenario, _registry())

    def impulse(t: float) -> float:
        return quad(lambda s: float(models.thrust(s)), 0.0, t, points=[0.5, 1.0, 1.5])[0]

    t_half = brentq(lambda t: impulse(t) - 0.5 * impulse(2.0), 0.0, 2.0)
    assert _burnt(models, t_half) == pytest.approx(0.5 * scenario.motor.propellant_mass, rel=1e-6)


def test_a_constant_thrust_curve_burns_like_the_constant_rate() -> None:
    flat = {"kind": "samples", "t": [0.0, 2.0], "F": [100.0, 100.0]}
    rate = resolve_scenario_models(_scenario(thrust_curve=flat), _registry())
    curve = resolve_scenario_models(
        _scenario(thrust_curve=flat, propellant_use="thrust-curve"), _registry()
    )
    for t in (0.0, 0.3, 1.99, 2.0):
        assert float(curve.mass_flow_rate(t)) == pytest.approx(
            float(rate.mass_flow_rate(t)), rel=1e-12
        )
