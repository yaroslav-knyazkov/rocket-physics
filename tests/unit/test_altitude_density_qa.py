"""QA additions for altitude-dependent density: ISA table values, batch members at different
altitudes, rail phase at altitude, and a site above sea level (no double-counted elevation)."""

from __future__ import annotations

import importlib
import tomllib
from pathlib import Path

import numpy as np
import pytest
from flight_helpers import FlatGravity, G, run_along_rail
from scipy.integrate import solve_ivp

import rocket_physics.api as api
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.simulations.flight import run_flight
from rocket_physics.types.frames import LaunchFrame

DEMO_ROCKET_TOML = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"

# Published ISA (ISO 2533 / USSA-1976) table: km -> (T [K], p [Pa], rho [kg/m^3], a [m/s]).
ISA_TABLE = {
    0: (288.15, 101325.0, 1.2250, 340.294),
    1: (281.65, 89874.6, 1.1117, 336.434),
    5: (255.65, 54019.9, 0.73643, 320.545),
    11: (216.65, 22632.1, 0.36392, 295.070),
}


@pytest.fixture(autouse=True)
def _fresh_api_registries():
    importlib.reload(api)
    yield
    importlib.reload(api)


@pytest.mark.parametrize("km", sorted(ISA_TABLE))
def test_isa_matches_published_table(km: int) -> None:
    t, p, rho, a = ISA_TABLE[km]
    s = Isa(IsaConfig()).state(np.array([km * 1000.0]))
    assert s.ambient_temperature[0] == pytest.approx(t, abs=0.01)
    assert s.ambient_pressure[0] == pytest.approx(p, rel=1e-5)
    assert s.density[0] == pytest.approx(rho, rel=1e-3)
    assert s.speed_of_sound[0] == pytest.approx(a, rel=1e-4)


def _isa_rho(h):
    t = 288.15 - 0.0065 * h
    return 101325.0 * (t / 288.15) ** (G / (0.0065 * 287.05287)) / (287.05287 * t)


def _drag(drag_rho):
    return lambda t, h, v: 0.5 * drag_rho(np.asarray(h)) * v**2 * 0.01 * 0.5


def _coast(h0_list, drag_rho, *, t_end=30.0, n=3001):
    """Members in the air at altitudes `h0_list`, all climbing at 250 m/s."""
    y0 = np.zeros((len(h0_list), 7))
    y0[:, 2] = -np.asarray(h0_list)  # Down
    y0[:, 5] = -250.0
    y0[:, 6] = 5.0
    return run_flight(
        LaunchFrame(earth="flat", latitude=0.0, elevation=0.0),
        y0,
        np.linspace(0.0, t_end, n),
        rail_direction=np.tile([0.0, 0.0, -1.0], (len(h0_list), 1)),
        rail_length=None,
        gravity=FlatGravity(),
        thrust=lambda t: 0.0,
        drag=_drag(drag_rho),
        mass_flow_rate=lambda t: 0.0,
    )


def _rail_exit_speed(h0, drag_rho):
    """Vertical rail of 50 m on a pad at altitude `h0`, entered at 250 m/s."""
    result = run_along_rail(
        np.linspace(0.0, 3.0, 301),
        h0=h0,
        speed0=250.0,
        mass=5.0,
        drag=_drag(drag_rho),
        rail_length=50.0,
    )
    return result.metrics["rail_exit_speed"]


def _scipy_coast(h0, rho_fn, t_end=30.0):
    def ode(t, y):
        return [y[1], -G - 0.5 * rho_fn(y[0]) * y[1] * abs(y[1]) * 0.01 * 0.5 / 5.0]

    ap = lambda t, y: y[1]  # noqa: E731
    ap.terminal = True
    ap.direction = -1
    sol = solve_ivp(ode, (0, t_end), [h0, 250.0], events=ap, rtol=1e-11, atol=1e-11)
    return float(sol.y_events[0][0][0])


def test_batch_members_at_different_altitudes_each_use_their_own_density() -> None:
    h0s = [0.0, 4000.0, 9000.0]
    batch = _coast(h0s, _isa_rho)
    apogees = np.max(batch.trajectory.altitude, axis=1)
    for h0, apogee in zip(h0s, apogees, strict=True):
        assert apogee == pytest.approx(_scipy_coast(h0, _isa_rho), abs=0.05)
        single = _coast([h0], _isa_rho)
        np.testing.assert_allclose(
            batch.trajectory.y[h0s.index(h0)], single.trajectory.y[0], rtol=1e-12, atol=1e-9
        )
    # higher start -> thinner air -> larger gain
    assert (apogees - np.array(h0s))[2] > (apogees - np.array(h0s))[0]


def test_rail_phase_drag_uses_member_altitude() -> None:
    # Heavy drag so that the density at the rail altitude dominates the rail exit speed.
    exits = np.array(
        [_rail_exit_speed(h0, lambda h: 3.0 * _isa_rho(h) / 1.225) for h0 in (0.0, 9000.0)]
    )

    def ref(h0):
        rho = lambda h: 3.0 * _isa_rho(h) / 1.225  # noqa: E731

        def ode(t, y):
            return [y[1], -G - 0.5 * rho(y[0]) * y[1] * abs(y[1]) * 0.01 * 0.5 / 5.0]

        hit = lambda t, y: y[0] - h0 - 50.0  # noqa: E731
        hit.terminal = True
        sol = solve_ivp(ode, (0, 3), [h0, 250.0], events=hit, rtol=1e-11, atol=1e-11)
        return float(sol.y_events[0][0][1])

    assert exits[0] == pytest.approx(ref(0.0), rel=1e-4)
    assert exits[1] == pytest.approx(ref(9000.0), rel=1e-4)
    assert exits[1] > exits[0] + 5.0


def test_site_above_sea_level_uses_isa_at_absolute_altitude() -> None:
    """Site elevation 1500 m: air density at the pad is ISA(1500), not ISA(3000) (no double
    counting) and not ISA(0)."""
    data = tomllib.loads(DEMO_ROCKET_TOML.read_text(encoding="utf-8"))
    data["site"]["rail_elevation"] = 90.0
    data["site"]["elevation"] = 1500.0
    data["environment"]["atmosphere"] = {"name": "isa"}
    res = api.run_simulation("flight", data)
    gain_isa = res.metrics["apogee"] - 1500.0

    t_curve, f_curve = [0.0, 0.5, 1.0, 1.5, 2.0], [100.0, 150.0, 150.0, 120.0, 0.0]

    def apogee_with(rho_fn):
        def ode(t, y):
            m = 5.5 - 0.25 * min(t, 2.0)
            d = 0.5 * rho_fn(y[0]) * y[1] * abs(y[1]) * 0.02 * 0.3
            return [y[1], (np.interp(t, t_curve, f_curve) - d) / m - G]

        ap = lambda t, y: y[1]  # noqa: E731
        ap.terminal = True
        ap.direction = -1
        sol = solve_ivp(ode, (0, 120), [1500.0, 0.0], events=ap, rtol=1e-10, atol=1e-10)
        return float(sol.y_events[0][0][0]) - 1500.0

    assert gain_isa == pytest.approx(apogee_with(_isa_rho), abs=0.05)
    assert abs(gain_isa - apogee_with(lambda h: _isa_rho(h + 1500.0))) > 0.05
    assert abs(gain_isa - apogee_with(lambda h: _isa_rho(0.0))) > 0.05
