"""Drag is evaluated at the vehicle's current altitude, and a scenario can pick the ISA atmosphere.

References are independent of the library: scipy `solve_ivp` on hand-written vertical ODEs, with
the ISA troposphere written out in closed form here.
"""

from __future__ import annotations

import importlib
import tomllib
from pathlib import Path

import numpy as np
import pytest
from scipy.integrate import solve_ivp

import rocket_physics.api as api
from rocket_physics.dynamics.rhs_point import make_point_mass_rail_rhs, make_point_mass_rhs
from rocket_physics.errors import ModelError
from rocket_physics.models.atmosphere.isa import IsaTroposphere, IsaTroposphereConfig
from rocket_physics.simulations.flight import run_flight
from rocket_physics.types.state import point_state

G = 9.80665
DEMO_ROCKET_TOML = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"


@pytest.fixture(autouse=True)
def _fresh_api_registries():
    importlib.reload(api)
    yield
    importlib.reload(api)


def _demo_config(*, rail_elevation: float = 90.0, atmosphere: dict | None = None) -> dict:
    data = tomllib.loads(DEMO_ROCKET_TOML.read_text(encoding="utf-8"))
    data["site"]["rail_elevation"] = rail_elevation
    if atmosphere is not None:
        data["environment"]["atmosphere"] = atmosphere
    return data


def _isa_density(h: float) -> float:
    """ISA troposphere density, written out from the standard's constants."""
    t0, p0, lapse, r_air, g0 = 288.15, 101325.0, -0.0065, 287.05287, 9.80665
    t = t0 + lapse * h
    p = p0 * (t / t0) ** (-g0 / (lapse * r_air))
    return p / (r_air * t)


def _reference_vertical_apogee(density, *, h0: float) -> tuple[float, float]:
    """Apogee altitude and time of the demo rocket flown vertically from rest: thrust curve
    (0->100 N ... 2 s), linear burn 5.5 -> 5.0 kg, quadratic drag with C_X0 = 0.3, S = 0.02."""
    t_curve, f_curve = [0.0, 0.5, 1.0, 1.5, 2.0], [100.0, 150.0, 150.0, 120.0, 0.0]

    def ode(t, y):
        h, v = y
        mass = 5.5 - 0.25 * min(t, 2.0)
        drag = 0.5 * density(h) * v * abs(v) * 0.02 * 0.3
        return [v, (np.interp(t, t_curve, f_curve) - drag) / mass - G]

    def apogee(t, y):
        return y[1]

    apogee.terminal = True
    apogee.direction = -1
    sol = solve_ivp(
        ode, (0.0, 120.0), [h0, 0.0], events=apogee, rtol=1e-10, atol=1e-10, max_step=0.005
    )
    return float(sol.y_events[0][0][0]), float(sol.t_events[0][0])


# -- the drag callable is handed the current altitude -----------------------------------------


def test_free_flight_rhs_hands_the_state_altitude_to_drag() -> None:
    layout = point_state(d=1)
    seen: list[float] = []

    def drag(t, h, v):
        seen.extend(np.ravel(h))
        return 0.0

    rhs = make_point_mass_rhs(
        layout,
        gravity_magnitude=lambda h: np.full_like(h, G),
        thrust=lambda t: 0.0,
        drag=drag,
        mass_flow_rate=lambda t: 0.0,
    )
    rhs(0.0, np.array([[123.0, 10.0, 5.0], [456.0, 10.0, 5.0]]))  # h, V, mass per member
    assert seen == [123.0, 456.0]


def test_rail_rhs_hands_the_state_altitude_to_drag() -> None:
    layout = point_state(d=1)
    seen: list[float] = []

    def drag(t, h, v):
        seen.extend(np.ravel(h))
        return 0.0

    y = np.array([[123.0, 10.0, 5.0]])
    rhs = make_point_mass_rail_rhs(
        layout,
        gravity_magnitude=lambda h: np.full_like(h, G),
        thrust=lambda t: 0.0,
        drag=drag,
        mass_flow_rate=lambda t: 0.0,
        origin=y,
    )
    rhs(0.0, y)
    assert seen == [123.0]


# -- thinning air raises the apogee, and matches an independent integration ---------------------


def _coast_apogee(density) -> float:
    """Vertical coast from 300 m/s with quadratic drag, through `run_flight`."""
    layout = point_state(d=1)
    y0 = np.array([[0.0, 300.0, 5.0]])
    t_grid = np.linspace(0.0, 40.0, 4001)
    result = run_flight(
        layout,
        y0,
        t_grid,
        gravity_magnitude=lambda h: np.full_like(h, G),
        thrust=lambda t: 0.0,
        drag=lambda t, h, v: 0.5 * density(h) * v**2 * 0.01 * 0.5,
        mass_flow_rate=lambda t: 0.0,
    )
    return result.metrics["apogee"]


def test_falling_density_raises_apogee_and_matches_scipy() -> None:
    scale_height = 8000.0

    def thinning(h):
        return 1.2 * np.exp(-np.asarray(h) / scale_height)

    def constant(h):
        return np.full_like(np.asarray(h, dtype=float), 1.2)

    def ode(t, y):
        h, v = y
        return [v, -G - 0.5 * thinning(h) * v * abs(v) * 0.01 * 0.5 / 5.0]

    sol = solve_ivp(ode, (0.0, 40.0), [0.0, 300.0], rtol=1e-11, atol=1e-11, dense_output=True)
    reference = float(np.max(sol.sol(np.linspace(0.0, 40.0, 40001))[0]))

    assert _coast_apogee(thinning) == pytest.approx(reference, rel=1e-6)
    assert _coast_apogee(thinning) > _coast_apogee(constant) + 10.0


def test_constant_density_gives_the_same_trajectory_whatever_the_altitude_argument() -> None:
    """Bit-identical to the old `drag(t, V)`: a drag that ignores altitude changes nothing."""
    layout = point_state(d=1)
    y0 = np.array([[0.0, 100.0, 5.0]])
    t_grid = np.linspace(0.0, 5.0, 501)
    common = dict(
        gravity_magnitude=lambda h: np.full_like(h, G),
        thrust=lambda t: 0.0,
        mass_flow_rate=lambda t: 0.0,
    )
    plain = run_flight(layout, y0, t_grid, drag=lambda t, h, v: 0.01 * v**2, **common)
    # Same law, but written so that it reads `h` (and so would notice a wrong one).
    reading_h = run_flight(layout, y0, t_grid, drag=lambda t, h, v: 0.01 * v**2 + 0.0 * h, **common)
    np.testing.assert_array_equal(plain.trajectory.y, reading_h.trajectory.y)


# -- scenario level: the ISA atmosphere ---------------------------------------------------------


def test_isa_is_selectable_in_a_scenario_and_matches_an_independent_integration() -> None:
    config = _demo_config(rail_elevation=90.0, atmosphere={"name": "isa"})
    result = api.run_simulation("flight", config)

    apogee_h, apogee_t = _reference_vertical_apogee(_isa_density, h0=100.0)
    trajectory = result.trajectory
    i = int(np.argmax(trajectory.altitude[0]))
    assert result.provenance.model_selection["atmosphere"] == "isa"
    assert trajectory.altitude[0, i] == pytest.approx(apogee_h, abs=0.05)
    assert trajectory.t[i] == pytest.approx(apogee_t, abs=0.02)


def test_isa_lets_the_rocket_climb_higher_than_sea_level_constant_density() -> None:
    isa = api.run_simulation("flight", _demo_config(atmosphere={"name": "isa"}))
    sea_level = api.run_simulation("flight", _demo_config())  # constant 1.225 kg/m^3
    assert isa.metrics["apogee"] > sea_level.metrics["apogee"]


def test_isa_adapter_refuses_altitudes_where_the_lapse_formula_breaks_down() -> None:
    isa = IsaTroposphere(IsaTroposphereConfig())
    assert np.all(np.isfinite(isa.state(np.array([0.0, 11_000.0, 20_000.0])).density))
    with pytest.raises(ModelError):
        isa.state(np.array([50_000.0]))


# -- rail phase with the rail at exactly 90 degrees, through the public API ---------------------


def test_rail_phase_at_exactly_90_degrees_completes_with_physical_values() -> None:
    result = api.run_simulation("flight", _demo_config(rail_elevation=90.0))

    trajectory = result.trajectory
    assert np.all(np.isfinite(trajectory.y))
    apogee_h, apogee_t = _reference_vertical_apogee(lambda h: 1.225, h0=100.0)
    i = int(np.argmax(trajectory.altitude[0]))
    assert trajectory.altitude[0, i] == pytest.approx(apogee_h, abs=0.05)
    assert trajectory.t[i] == pytest.approx(apogee_t, abs=0.02)
    # Exactly vertical: no sideways drift (cos(pi/2) is ~6e-17, not 0), and it falls back.
    assert np.max(np.abs(trajectory.y[0, :, trajectory.layout.slices["x"]])) < 1e-9
    assert trajectory.altitude[0, -1] < apogee_h
    assert result.metrics["rail_exit_speed"] == pytest.approx(
        _reference_speed_at_height(100.0 + 3.0), rel=1e-4
    )


def _reference_speed_at_height(target: float) -> float:
    """Speed of the demo rocket (constant 1.225 kg/m^3) when it first reaches `target` metres."""
    t_curve, f_curve = [0.0, 0.5, 1.0, 1.5, 2.0], [100.0, 150.0, 150.0, 120.0, 0.0]

    def ode(t, y):
        h, v = y
        drag = 0.5 * 1.225 * v * abs(v) * 0.02 * 0.3
        return [v, (np.interp(t, t_curve, f_curve) - drag) / (5.5 - 0.25 * t) - G]

    def reached(t, y):
        return y[0] - target

    reached.terminal = True
    sol = solve_ivp(
        ode, (0.0, 2.0), [100.0, 0.0], events=reached, rtol=1e-10, atol=1e-10, max_step=0.005
    )
    return float(sol.y_events[0][0][1])
