"""dynamics/rhs_point.py: M1, the zero-lift gravity turn (§5.4.1) -- THE ONLY DYNAMICS MODEL IN
SCOPE (RP-008).

Seam under test: `make_point_mass_rhs(layout, ...)` returns an `Integrator`-shaped
`RHS = Callable[[float, ndarray], ndarray]` closure. These tests exercise that closure directly
against the documented equations -- they do not integrate a trajectory (that is
`tests/analytic/test_vacuum_ballistic.py`'s job, one layer up).
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from rocket_physics.dynamics.rhs_point import DEFAULT_V_EPS, make_point_mass_rhs
from rocket_physics.errors import ModelError
from rocket_physics.types.state import point_state

G = 9.80665


def _rhs(*, d, thrust=0.0, drag=0.0, mass_flow_rate=0.0, g=G, v_eps=DEFAULT_V_EPS):
    layout = point_state(d=d)
    return layout, make_point_mass_rhs(
        layout,
        gravity_magnitude=lambda h: np.full_like(np.asarray(h, dtype=float), g),
        thrust=lambda t: thrust,
        drag=lambda t, h, v: drag,
        mass_flow_rate=lambda t: mass_flow_rate,
        v_eps=v_eps,
    )


def test_rejects_a_non_point_layout() -> None:
    from rocket_physics.types.state import planar_state

    with pytest.raises(ModelError):
        make_point_mass_rhs(
            planar_state(),
            gravity_magnitude=lambda h: h,
            thrust=lambda t: 0.0,
            drag=lambda t, h, v: 0.0,
            mass_flow_rate=lambda t: 0.0,
        )


# -- d=1: vertical ascent, theta fixed at pi/2 (the dtheta/dt equation drops out) ----------------


def test_d1_dh_dt_equals_v_at_vertical_incidence() -> None:
    layout, rhs = _rhs(d=1)
    y = np.array([[0.0, 20.0, 5.5]])  # h, V, mass
    dy = rhs(0.0, y)
    h_dot = dy[0, layout.slices["h"]][0]
    assert h_dot == pytest.approx(20.0)


def test_d1_dv_dt_is_minus_g_with_no_thrust_or_drag() -> None:
    layout, rhs = _rhs(d=1)
    y = np.array([[0.0, 20.0, 5.5]])
    dy = rhs(0.0, y)
    v_dot = dy[0, layout.slices["V"]][0]
    assert v_dot == pytest.approx(-G)


def test_d1_dv_dt_includes_net_axial_force_over_mass() -> None:
    layout, rhs = _rhs(d=1, thrust=100.0, drag=20.0)
    y = np.array([[0.0, 20.0, 4.0]])  # mass = 4 kg
    dy = rhs(0.0, y)
    v_dot = dy[0, layout.slices["V"]][0]
    assert v_dot == pytest.approx((100.0 - 20.0) / 4.0 - G)


def test_d1_dmass_dt_is_minus_the_mass_flow_rate() -> None:
    layout, rhs = _rhs(d=1, mass_flow_rate=0.25)
    y = np.array([[0.0, 20.0, 5.5]])
    dy = rhs(0.0, y)
    m_dot = dy[0, layout.slices["mass"]][0]
    assert m_dot == pytest.approx(-0.25)


# -- d=2: planar gravity turn, theta is a real state ----------------------------------------------


def test_d2_dv_dt_matches_the_gravity_turn_equation() -> None:
    layout, rhs = _rhs(d=2)
    theta = math.radians(30.0)
    y = np.array([[0.0, 0.0, 50.0, theta, 5.5]])  # x, h, V, theta, mass
    dy = rhs(0.0, y)
    v_dot = dy[0, layout.slices["V"]][0]
    assert v_dot == pytest.approx(-G * math.sin(theta))


def test_d2_dtheta_dt_matches_the_gravity_turn_equation_away_from_v_zero() -> None:
    layout, rhs = _rhs(d=2)
    theta = math.radians(30.0)
    V = 50.0
    y = np.array([[0.0, 0.0, V, theta, 5.5]])
    dy = rhs(0.0, y)
    theta_dot = dy[0, layout.slices["theta"]][0]
    assert theta_dot == pytest.approx(-G * math.cos(theta) / V)


def test_d2_dx_dt_and_dh_dt_match_velocity_components() -> None:
    layout, rhs = _rhs(d=2)
    theta = math.radians(30.0)
    V = 50.0
    y = np.array([[0.0, 0.0, V, theta, 5.5]])
    dy = rhs(0.0, y)
    assert dy[0, layout.slices["x"]][0] == pytest.approx(V * math.cos(theta))
    assert dy[0, layout.slices["h"]][0] == pytest.approx(V * math.sin(theta))


# -- d=3: psi present and constant -----------------------------------------------------------------


def test_d3_dpsi_dt_is_always_zero() -> None:
    layout, rhs = _rhs(d=3)
    theta = math.radians(45.0)
    psi = math.radians(10.0)
    y = np.array([[0.0, 0.0, 0.0, 50.0, theta, psi, 5.5]])  # x, y, h, V, theta, psi, mass
    dy = rhs(0.0, y)
    assert dy[0, layout.slices["psi"]][0] == 0.0


def test_d3_dx_dt_and_dy_dt_use_cos_and_sin_of_psi() -> None:
    layout, rhs = _rhs(d=3)
    theta = math.radians(45.0)
    psi = math.radians(10.0)
    V = 50.0
    y = np.array([[0.0, 0.0, 0.0, V, theta, psi, 5.5]])
    dy = rhs(0.0, y)
    expected_x_dot = V * math.cos(theta) * math.cos(psi)
    expected_y_dot = V * math.cos(theta) * math.sin(psi)
    assert dy[0, layout.slices["x"]][0] == pytest.approx(expected_x_dot)
    assert dy[0, layout.slices["y"]][0] == pytest.approx(expected_y_dot)


# -- the mandatory V -> 0 guard (§5.4.1): dtheta/dt is singular there, so it must be held, not
# raise and not NaN. Exactly the state at ignition, and near-exactly a vertical apogee. ---------


@pytest.mark.parametrize("d", [2, 3])
def test_theta_dot_is_held_at_zero_when_v_is_exactly_zero(d: int) -> None:
    layout, rhs = _rhs(d=d)
    y = np.zeros((1, layout.n_state))
    y[0, layout.slices["mass"]] = 5.5
    y[0, layout.slices["V"]] = 0.0
    dy = rhs(0.0, y)
    theta_dot = dy[0, layout.slices["theta"]][0]
    assert theta_dot == 0.0
    assert np.all(np.isfinite(dy))


@pytest.mark.parametrize("d", [2, 3])
def test_theta_dot_is_held_below_the_v_eps_threshold_not_just_at_exact_zero(d: int) -> None:
    layout, rhs = _rhs(d=d, v_eps=1e-3)
    y = np.zeros((1, layout.n_state))
    y[0, layout.slices["mass"]] = 5.5
    y[0, layout.slices["V"]] = 1e-6  # below v_eps, but not literally zero
    y[0, layout.slices["theta"]] = math.radians(45.0)
    dy = rhs(0.0, y)
    assert dy[0, layout.slices["theta"]][0] == 0.0
    assert np.all(np.isfinite(dy))


def test_theta_dot_is_not_held_just_above_the_v_eps_threshold() -> None:
    layout, rhs = _rhs(d=2, v_eps=1e-3)
    theta = math.radians(45.0)
    V = 1e-2  # comfortably above v_eps
    y = np.array([[0.0, 0.0, V, theta, 5.5]])
    dy = rhs(0.0, y)
    theta_dot = dy[0, layout.slices["theta"]][0]
    assert theta_dot == pytest.approx(-G * math.cos(theta) / V)


# -- D3: ensemble batch matches evaluating each member alone --------------------------------------


def test_batch_evaluation_matches_evaluating_each_member_alone() -> None:
    layout, rhs = _rhs(d=2, thrust=100.0, drag=10.0, mass_flow_rate=0.1)
    batch = np.array(
        [
            [0.0, 0.0, 50.0, math.radians(80.0), 5.5],
            [1.0, 10.0, 0.0, math.radians(30.0), 4.0],  # a V=0 member in the same batch
            [2.0, 20.0, 30.0, math.radians(45.0), 3.0],
        ]
    )
    batch_dy = rhs(1.0, batch)
    for i in range(batch.shape[0]):
        single_dy = rhs(1.0, batch[i : i + 1])
        np.testing.assert_allclose(batch_dy[i], single_dy[0])


# -- drag opposes the motion on descent (V < 0), not just on ascent ----------------------------


@pytest.mark.parametrize("d", [1, 2, 3])
def test_drag_decelerates_the_fall_when_v_is_negative(d: int) -> None:
    layout = point_state(d=d)
    rhs = make_point_mass_rhs(
        layout,
        gravity_magnitude=lambda h: np.full_like(np.asarray(h, dtype=float), G),
        thrust=lambda t: 0.0,
        drag=lambda t, h, v: 0.01 * np.asarray(v) ** 2,  # even in V, like `drag_force`
        mass_flow_rate=lambda t: 0.0,
    )
    y = np.zeros((1, layout.n_state))
    y[0, layout.slices["V"]] = -50.0
    y[0, layout.slices["mass"]] = 5.0
    if d >= 2:
        y[0, layout.slices["theta"]] = math.pi / 2
    dv = rhs(0.0, y)[0, layout.slices["V"]][0]
    # weight pulls down (-g), drag (25 N / 5 kg = +5 m/s^2) pushes up: less negative than -g.
    assert dv == pytest.approx(-G + 5.0)


def test_drag_receives_the_speed_magnitude_not_the_signed_velocity() -> None:
    seen: list[float] = []
    layout = point_state(d=1)

    def drag(t, h, v):
        seen.extend(np.ravel(v))
        return 0.0

    rhs = make_point_mass_rhs(
        layout,
        gravity_magnitude=lambda h: np.full_like(np.asarray(h, dtype=float), G),
        thrust=lambda t: 0.0,
        drag=drag,
        mass_flow_rate=lambda t: 0.0,
    )
    rhs(0.0, np.array([[0.0, -30.0, 5.0]]))
    assert seen == [30.0]


def test_drag_at_v_zero_is_passed_through_unchanged() -> None:
    """V >= 0 keeps the historical expression: a drag model that is nonzero at V = 0 (a constant
    adapter) is still subtracted there, bit-identically."""
    layout, rhs = _rhs(d=1, drag=7.0)
    dv = rhs(0.0, np.array([[0.0, 0.0, 5.0]]))[0, layout.slices["V"]][0]
    assert dv == -G - 7.0 / 5.0
