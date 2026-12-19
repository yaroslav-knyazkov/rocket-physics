"""Simplified launch-rail phase for the point-mass model (`dev/docs/latex/systems/rail.tex`,
"Simplified"): attitude locked to the rail, translation along it, hold-down on the pad, a permanent
release once travel reaches `rail_length`, then M1.

Seam under test: `run_flight(..., rail_length=L)` -- the rail-phase stepping lives there. The
reference solutions below are written independently of the library's own RHS (scipy `solve_ivp`
on hand-written ODEs).
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from rocket_physics.simulations.flight import run_flight
from rocket_physics.types.state import point_state

G = 9.80665

# Sounding-rocket constants: a thrust curve starting at 0 N, an 84 deg rail of 12 m.
T_SAMPLES = np.array([0.0, 0.012, 0.052, 0.159, 2.198, 2.514, 3.021, 3.104, 3.273, 3.3])
F_SAMPLES = np.array(
    [0.0, 1582.739, 1365.5, 1278.04, 990.27, 719.427, 239.809, 160.813, 107.209, 0.0]
)
DRY, PROP, BURN = 6.937, 1.567, 3.3
RHO, S_REF, CD = 1.2063, 0.005026548245743669, 0.5
RAIL_L, RAIL_ELEV = 12.0, 84.0
H0 = 160.0


def _thrust(t: float) -> np.ndarray:
    return np.asarray(np.interp(t, T_SAMPLES, F_SAMPLES))


def _drag(t: float, h: np.ndarray, v: np.ndarray) -> np.ndarray:
    return 0.5 * RHO * np.asarray(v) ** 2 * S_REF * CD


def _mdot(t: float) -> float:
    return PROP / BURN if t < BURN else 0.0


def _kwargs(thrust=_thrust, drag=_drag, mdot=_mdot, g=G):
    return dict(
        gravity_magnitude=lambda h: np.full_like(np.asarray(h, dtype=float), g),
        thrust=thrust,
        drag=drag,
        mass_flow_rate=mdot,
    )


def _y0(d: int, *, theta_deg=RAIL_ELEV, psi_deg=133.0, mass=DRY + PROP, v0=0.0, n=1):
    layout = point_state(d=d)
    y0 = np.zeros((n, layout.n_state))
    y0[:, layout.slices["h"]] = H0
    y0[:, layout.slices["V"]] = v0
    y0[:, layout.slices["mass"]] = mass
    if d >= 2:
        y0[:, layout.slices["theta"]] = math.radians(theta_deg)
    if d == 3:
        y0[:, layout.slices["psi"]] = math.radians(psi_deg)
    return layout, y0


def _col(result, name):
    traj = result.trajectory
    return traj.y[..., traj.layout.slices[name]].squeeze(-1)


def _reference(t_end: float, *, theta0=math.radians(RAIL_ELEV), mass0=DRY + PROP):
    """Independent reference: along-rail ODE until travel == L, then the gravity-turn ODE.
    Returns (t_release, V_release, final [x, h, V, theta] at t_end)."""

    def m_of(t):
        return mass0 - _mdot_int(t)

    def _mdot_int(t):
        return PROP * min(t, BURN) / BURN

    def rail(t, u):  # u = [s, V]
        s, v = u
        a = (_thrust(t) - _drag(t, H0, v)) / m_of(t) - G * math.sin(theta0)
        if v <= 0.0 and s <= 0.0 and a <= 0.0:
            return [0.0, 0.0]
        return [v, a]

    def clear(t, u):
        return u[0] - RAIL_L

    clear.terminal = True
    clear.direction = 1
    sol = solve_ivp(
        rail, (0.0, 10.0), [0.0, 0.0], events=clear, rtol=1e-11, atol=1e-12, max_step=1e-3
    )
    t_rel = float(sol.t_events[0][0])
    v_rel = float(sol.y_events[0][0][1])

    def free(t, u):  # u = [x, h, V, theta]
        x, h, v, th = u
        a = (_thrust(t) - _drag(t, H0, v)) / m_of(t) - G * math.sin(th)
        return [v * math.cos(th), v * math.sin(th), a, -G * math.cos(th) / v]

    s_rel = RAIL_L
    u0 = [s_rel * math.cos(theta0), s_rel * math.sin(theta0), v_rel, theta0]
    sol2 = solve_ivp(free, (t_rel, t_end), u0, rtol=1e-11, atol=1e-12, max_step=1e-3)
    return t_rel, v_rel, sol2.y[:, -1]


def _grid(dt: float, t_end: float) -> np.ndarray:
    return np.linspace(0.0, t_end, int(round(t_end / dt)) + 1)


# -- the bug: theta jumps in the first step with a thrust curve starting at 0 N -------------------


def test_theta_stays_exactly_at_the_rail_value_while_on_the_rail() -> None:
    layout, y0 = _y0(2)
    result = run_flight(layout, y0, _grid(0.01, 2.0), rail_length=RAIL_L, **_kwargs())
    t_rel, _, _ = _reference(2.0)
    theta = _col(result, "theta")[0]
    on_rail = result.trajectory.t < t_rel - 0.01
    assert on_rail.sum() > 3
    np.testing.assert_array_equal(theta[on_rail], math.radians(RAIL_ELEV))
    # no jump at or after release: theta decreases smoothly from the rail value
    dtheta = np.diff(theta)
    assert np.all(np.abs(dtheta) < math.radians(0.5))


def test_reference_flight_matches_an_independent_reference() -> None:
    t_end = 10.0
    layout, y0 = _y0(2)
    result = run_flight(layout, y0, _grid(0.00125, t_end), rail_length=RAIL_L, **_kwargs())
    t_rel, v_rel, final = _reference(t_end)
    x, h, v, th = final

    assert result.metrics["rail_exit_speed"] == pytest.approx(v_rel, rel=1e-5)
    assert _col(result, "x")[0, -1] == pytest.approx(x, rel=1e-4)
    assert _col(result, "h")[0, -1] - H0 == pytest.approx(h, rel=1e-5)
    assert _col(result, "V")[0, -1] == pytest.approx(v, rel=1e-4)
    assert _col(result, "theta")[0, -1] == pytest.approx(th, abs=1e-4)
    assert t_rel > 0.05  # the vehicle really spent time on the rail


# -- hold-down -----------------------------------------------------------------------------------


def test_vehicle_is_held_on_the_pad_while_thrust_is_below_weight() -> None:
    delayed = lambda t: np.asarray(0.0 if t < 0.5 else 400.0)  # noqa: E731
    layout, y0 = _y0(3, theta_deg=84.0)
    result = run_flight(
        layout,
        y0,
        _grid(0.01, 1.0),
        rail_length=RAIL_L,
        **_kwargs(thrust=delayed, drag=lambda t, h, v: 0.0, mdot=lambda t: 0.1),
    )
    t = result.trajectory.t
    held = t < 0.5 - 1e-9  # the t = 0.5 sample is the end of a step whose k4 stage sees 400 N
    for name in ("V", "h", "x", "y"):
        col = _col(result, name)[0]
        expected = H0 if name == "h" else 0.0
        np.testing.assert_array_equal(col[held], expected)  # exactly at rest on the pad
    mass = _col(result, "mass")[0]
    assert mass[held][-1] < mass[0]  # propellant burns during hold-down
    assert _col(result, "V")[0, -1] > 0.0  # and it leaves once thrust exceeds weight


def test_vehicle_never_leaves_the_pad_when_thrust_never_exceeds_weight() -> None:
    weak = lambda t: np.asarray(10.0)  # noqa: E731  (< m g sin(theta) ~ 83 N)
    layout, y0 = _y0(2)
    result = run_flight(
        layout,
        y0,
        _grid(0.01, 3.0),
        rail_length=RAIL_L,
        **_kwargs(thrust=weak, drag=lambda t, h, v: 0.0, mdot=lambda t: 0.0),
    )
    np.testing.assert_array_equal(_col(result, "V")[0], 0.0)
    np.testing.assert_array_equal(_col(result, "h")[0], H0)
    np.testing.assert_array_equal(_col(result, "x")[0], 0.0)
    assert "rail_exit_speed" in result.metrics  # no raise when the rail is never left
    assert result.metrics["rail_exit_speed"] == 0.0


def test_vehicle_cannot_slide_below_the_pad_after_a_short_burst() -> None:
    """Thrust for 0.05 s only: the vehicle climbs a little, stops, slides back and rests on the
    pad (V = 0, travel = 0) -- it never goes below it."""
    burst = lambda t: np.asarray(2000.0 if t < 0.05 else 0.0)  # noqa: E731
    layout, y0 = _y0(1)
    result = run_flight(
        layout,
        y0,
        _grid(0.005, 3.0),
        rail_length=RAIL_L,
        **_kwargs(thrust=burst, drag=lambda t, h, v: 0.0, mdot=lambda t: 0.0),
    )
    h = _col(result, "h")[0]
    assert h.max() > H0 + 0.01  # it did lift off
    assert h.min() >= H0 - 1e-12
    assert h[-1] == pytest.approx(H0, abs=1e-12)
    assert _col(result, "V")[0, -1] == 0.0


# -- permanent release ---------------------------------------------------------------------------


@pytest.mark.parametrize("d", [1, 2, 3])
def test_release_is_permanent_a_vehicle_returning_through_the_pad_is_not_recaptured(
    d: int,
) -> None:
    """Vertical, vacuum, no thrust, V0 = 10 m/s, 1 m rail: the whole flight is the exact parabola
    h = h0 + V0 t - g t^2 / 2 -- through release at s = 1 m and down past the pad. A stateless
    "distance from pad < L" capture test would freeze it on the way back."""
    layout, y0 = _y0(d, theta_deg=90.0, v0=10.0, mass=5.0)
    t = _grid(0.01, 4.0)
    result = run_flight(
        layout,
        y0,
        t,
        rail_length=1.0,
        **_kwargs(thrust=lambda t: 0.0, drag=lambda t, h, v: 0.0, mdot=lambda t: 0.0),
    )
    expected_h = H0 + 10.0 * t - 0.5 * G * t**2
    np.testing.assert_allclose(_col(result, "h")[0], expected_h, atol=1e-9)
    assert _col(result, "h")[0, -1] < H0 - 10.0  # fell well below the pad
    # exit speed from V^2 = V0^2 - 2 g L
    assert result.metrics["rail_exit_speed"] == pytest.approx(math.sqrt(100.0 - 2 * G), rel=1e-9)


# -- release refinement and step-size convergence ------------------------------------------------


@pytest.mark.parametrize("dt", [0.1, 0.05, 0.013])
def test_rail_exit_speed_is_exact_regardless_of_step_size(dt: float) -> None:
    """Constant thrust, no drag, no mass flow: V_exit = sqrt(2 a L) exactly. The release instant is
    refined inside the step (bisection to 1e-12 s), so a coarse grid does not matter."""
    thrust = 200.0
    mass = 5.0
    a = thrust / mass - G * math.sin(math.radians(RAIL_ELEV))
    layout, y0 = _y0(2, mass=mass)
    result = run_flight(
        layout,
        y0,
        _grid(dt, 2.0) if dt != 0.013 else np.arange(0.0, 2.0, dt),
        rail_length=RAIL_L,
        **_kwargs(
            thrust=lambda t: np.asarray(thrust), drag=lambda t, h, v: 0.0, mdot=lambda t: 0.0
        ),
    )
    assert result.metrics["rail_exit_speed"] == pytest.approx(math.sqrt(2 * a * RAIL_L), rel=1e-9)


def test_reference_error_shrinks_with_the_step_size() -> None:
    t_end = 10.0
    _, _, final = _reference(t_end)
    errors = []
    for dt in (0.02, 0.005, 0.00125):
        layout, y0 = _y0(2)
        result = run_flight(layout, y0, _grid(dt, t_end), rail_length=RAIL_L, **_kwargs())
        errors.append(abs(_col(result, "h")[0, -1] - H0 - final[1]))
    assert errors[2] < errors[1] < errors[0]
    assert errors[2] < 5e-3


# -- dimensions and ensembles --------------------------------------------------------------------


def test_d1_d2_d3_agree_on_a_vertical_rail_launch() -> None:
    out = {}
    for d in (1, 2, 3):
        layout, y0 = _y0(d, theta_deg=90.0)
        out[d] = run_flight(layout, y0, _grid(0.01, 10.0), rail_length=RAIL_L, **_kwargs())
    for d in (2, 3):
        np.testing.assert_allclose(_col(out[d], "h"), _col(out[1], "h"), atol=1e-9)
        np.testing.assert_allclose(_col(out[d], "V"), _col(out[1], "V"), atol=1e-9)
        assert out[d].metrics["rail_exit_speed"] == pytest.approx(
            out[1].metrics["rail_exit_speed"], rel=1e-9
        )


def test_d3_downrange_follows_the_rail_azimuth() -> None:
    layout, y0 = _y0(3, psi_deg=133.0)
    result = run_flight(layout, y0, _grid(0.01, 10.0), rail_length=RAIL_L, **_kwargs())
    x, y = _col(result, "x")[0, -1], _col(result, "y")[0, -1]
    assert math.atan2(y, x) == pytest.approx(math.radians(133.0), abs=1e-9)
    np.testing.assert_array_equal(_col(result, "psi")[0], math.radians(133.0))


def test_ensemble_members_are_independent_one_held_one_released() -> None:
    """Member 0 is light (leaves the pad), member 1 is far too heavy for the thrust (held for the
    whole flight). Each equals its own single-member run."""
    layout, y0 = _y0(2, n=2)
    y0[0, layout.slices["mass"]] = DRY + PROP
    y0[1, layout.slices["mass"]] = 300.0
    t = _grid(0.01, 5.0)
    both = run_flight(layout, y0, t, rail_length=RAIL_L, **_kwargs())
    for member in (0, 1):
        single = run_flight(layout, y0[member : member + 1], t, rail_length=RAIL_L, **_kwargs())
        np.testing.assert_array_equal(both.trajectory.y[member], single.trajectory.y[0])
    assert _col(both, "h")[1, -1] == H0
    assert _col(both, "h")[0, -1] > H0 + 100.0
    assert both.metrics["rail_exit_speed"] > 0.0


def test_without_rail_length_the_run_is_the_plain_m1_integration() -> None:
    """Direct callers that pass no `rail_length` get no rail phase at all."""
    layout, y0 = _y0(2, theta_deg=90.0, v0=50.0, mass=5.0)
    result = run_flight(
        layout, y0, _grid(0.01, 2.0), **_kwargs(thrust=lambda t: 0.0, drag=lambda t, h, v: 0.0)
    )
    assert "rail_exit_speed" not in result.metrics
    t = result.trajectory.t
    np.testing.assert_allclose(_col(result, "h")[0], H0 + 50.0 * t - 0.5 * G * t**2, atol=1e-9)
