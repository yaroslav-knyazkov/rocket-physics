"""QA coverage gap: the pad hold-down is only exercised through `run_flight`, where the post-step
"back on the pad" clamp would mask a broken RHS hold-down. These tests hit
`make_point_mass_rail_rhs` directly (`rail.tex` eq:rail:holddown, eq:rail:along), including the
negative-`V` states an RK4 stage can produce, and the sign of drag."""

from __future__ import annotations

import math

import numpy as np
import pytest

from rocket_physics.dynamics.rhs_point import make_point_mass_rail_rhs
from rocket_physics.types.state import point_state

G = 9.80665
THETA = math.radians(84.0)


def _rhs(layout, y0, thrust=0.0, drag_coeff=0.0):
    return make_point_mass_rail_rhs(
        layout,
        gravity_magnitude=lambda h: np.full_like(np.asarray(h, dtype=float), G),
        thrust=lambda t: np.asarray(thrust),
        drag=lambda t, h, v: drag_coeff * np.asarray(v) ** 2,
        mass_flow_rate=lambda t: 0.25,
        origin=y0,
    )


def _state(d, *, v=0.0, h_above_pad=0.0, mass=5.0):
    layout = point_state(d=d)
    y = np.zeros((1, layout.n_state))
    y[:, layout.slices["h"]] = 100.0 + h_above_pad
    y[:, layout.slices["V"]] = v
    y[:, layout.slices["mass"]] = mass
    if d >= 2:
        y[:, layout.slices["theta"]] = THETA
    if d == 3:
        y[:, layout.slices["psi"]] = 0.3
    return layout, y


@pytest.mark.parametrize("d", [1, 2, 3])
@pytest.mark.parametrize("v_stage", [0.0, -1e-3, -2.0])
def test_held_on_pad_has_zero_velocity_derivative_and_burns_mass(d: int, v_stage: float) -> None:
    layout, y = _state(d, v=0.0)
    origin = y.copy()
    y[:, layout.slices["V"]] = v_stage  # an RK4 stage may see slightly negative V at the pad
    rhs = _rhs(layout, origin, thrust=10.0)  # 10 N << m g sin(theta)
    dy = rhs(0.0, y)
    s = layout.slices
    assert dy[0, s["V"]][0] == 0.0
    assert dy[0, s["h"]][0] == 0.0
    for name in ("x", "y"):
        if name in s:
            assert dy[0, s[name]][0] == 0.0
    for name in ("theta", "psi"):
        if name in s:
            assert dy[0, s[name]][0] == 0.0
    assert dy[0, s["mass"]][0] == -0.25


def test_not_held_once_force_is_positive_or_off_the_pad() -> None:
    layout, y = _state(2)
    origin = y.copy()
    s = layout.slices
    up = _rhs(layout, origin, thrust=500.0)(0.0, y)
    assert up[0, s["V"]][0] == pytest.approx(500.0 / 5.0 - G * math.sin(THETA))
    # off the pad (s > 0) with negative net force the vehicle decelerates: no hold-down
    y2 = y.copy()
    y2[:, s["V"]] = 3.0
    y2[:, s["h"]] += 0.5
    y2[:, s["x"]] += 0.05
    dy = _rhs(layout, origin, thrust=0.0)(0.0, y2)
    assert dy[0, s["V"]][0] == pytest.approx(-G * math.sin(THETA))
    assert dy[0, s["h"]][0] == pytest.approx(3.0 * math.sin(THETA))


def test_drag_opposes_the_sign_of_v_on_the_rail() -> None:
    layout, y = _state(1, h_above_pad=1.0)
    origin = y.copy()
    origin[:, layout.slices["h"]] = 100.0
    s = layout.slices
    for v, sign in ((4.0, -1.0), (-4.0, +1.0)):
        y[:, s["V"]] = v
        dy = _rhs(layout, origin, thrust=0.0, drag_coeff=0.3)(0.0, y)
        expected = (sign * 0.3 * v**2) / 5.0 - G
        assert dy[0, s["V"]][0] == pytest.approx(expected)
