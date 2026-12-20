"""Simplified parachute descent (parachute.tex, `sec:systems-parachute:simplified`): the canopy
adds `D = -1/2 rho CdA |v_rel| v_rel` to the drag, opened at apogee (after a delay) or at a height
above the pad on the way down. References are closed forms or an independent `solve_ivp`. Axes are
North, East, Down, so up is negative.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from flight_helpers import FlatGravity, G
from scipy.integrate import solve_ivp

from rocket_physics.config.recovery import Parachute
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.errors import ModelError
from rocket_physics.models.atmosphere.constant import ConstantAtmosphere, ConstantAtmosphereConfig
from rocket_physics.simulations.flight import run_flight
from rocket_physics.types.frames import LaunchFrame

RHO = 1.2
MASS = 25.0
BODY_CDA = 0.01  # the bare rocket: small next to the canopy
FRAME = LaunchFrame(earth="flat", latitude=39.0, elevation=100.0)


def _chute(cda: float = 1.5, open_at: str = "apogee", **kwargs) -> Parachute:
    return Parachute(drag_coefficient=1.0, area=cda, open_at=open_at, **kwargs)  # type: ignore[arg-type]


def _fly(
    y0: np.ndarray,
    parachutes: list[Parachute],
    *,
    t_end: float = 200.0,
    dt: float = 0.01,
    wind: tuple[float, float, float] = (0.0, 0.0, 0.0),
    body_cda: float = BODY_CDA,
    **kwargs,
):
    n = y0.shape[0]
    return run_flight(
        FRAME,
        y0,
        np.linspace(0.0, t_end, int(round(t_end / dt)) + 1),
        rail_direction=np.tile(rail_direction_ned(90.0, 0.0), (n, 1)),
        rail_length=None,
        gravity=FlatGravity(),
        thrust=lambda t: 0.0,
        drag=lambda t, h, v: 0.5 * RHO * body_cda * np.asarray(v) ** 2,
        mass_flow_rate=lambda t: 0.0,
        air_velocity=lambda t, pos: np.broadcast_to(np.asarray(wind), pos.shape).copy(),
        parachutes=parachutes,
        atmosphere=ConstantAtmosphere(ConstantAtmosphereConfig(density_kg_m3=RHO)),
        **kwargs,
    )


def _state(vel: tuple[float, float, float], pos=(0.0, 0.0, 0.0), mass: float = MASS) -> np.ndarray:
    return np.array([[*pos, *vel, mass]])


def _times(result, kind: str, member: int = 0) -> list[float]:
    return [e.time for e in result.events.events if e.kind == kind and e.index == member]


def _terminal_speed(mass: float, cda: float) -> float:
    return math.sqrt(2 * mass * G / (RHO * cda))


# -- the descent ---------------------------------------------------------------------------------


def test_the_steady_descent_speed_is_the_canopy_sizing_equation() -> None:
    result = _fly(_state((0.0, 0.0, -100.0)), [_chute(1.5)], body_cda=0.0)
    landing = result.landings[0]
    assert landing is not None
    assert landing.speed == pytest.approx(_terminal_speed(MASS, 1.5), rel=1e-5)


def test_in_a_steady_wind_the_canopy_drifts_at_the_wind_speed() -> None:
    wind = (3.0, -4.0, 0.0)
    result = _fly(_state((0.0, 0.0, -100.0)), [_chute()], wind=wind)
    t_open = _times(result, "parachute_open")[0]
    traj = result.trajectory
    late = (traj.t > t_open + 15.0) & (traj.t < result.landings[0].time - 0.1)
    assert late.any()
    assert np.abs(traj.y[0, late, 3:5] - np.array([3.0, -4.0])).max() < 2e-3


def test_without_a_parachute_the_flight_is_the_ballistic_one() -> None:
    free = _fly(_state((0.0, 0.0, -100.0)), [], body_cda=0.0)
    assert free.landings[0].speed == pytest.approx(100.0, abs=1e-9)
    assert not _times(free, "parachute_open")


# -- against an independent solve_ivp ------------------------------------------------------------


def _reference(vel0, parachutes: list[tuple[float, str, float]], wind, body_cda=BODY_CDA):  # noqa: ANN001
    """Time and position (North, East) of the touch-down. `parachutes` are `(CdA, kind, value)`:
    `kind` is "delay" after apogee or "height" above the pad. Integrated piece by piece."""
    w = np.asarray(wind)

    def make(cda_of):
        def rhs(t, s):
            v_rel = s[3:6] - w
            cda = body_cda + cda_of(t, s)
            drag = -0.5 * RHO * cda * np.linalg.norm(v_rel) * v_rel / MASS
            return np.concatenate([s[3:6], drag + np.array([0.0, 0.0, G])])

        return rhs

    s = np.array([0.0, 0.0, 0.0, *vel0])
    t = 0.0
    apogee = lambda t, s: s[5]  # noqa: E731
    apogee.terminal, apogee.direction = True, 1
    first = solve_ivp(make(lambda t, s: 0.0), (0, 100), s, events=apogee, rtol=1e-12, atol=1e-12)
    t_ap, s = first.t_events[0][0], first.y_events[0][0]
    t = t_ap
    opened = 0.0
    for cda, kind, value in sorted(parachutes, key=lambda p: (p[1] != "delay", p[2])):
        if kind == "delay":
            t_open = t_ap + value
            piece = solve_ivp(
                make(lambda t, s, o=opened: o), (t, t_open), s, rtol=1e-12, atol=1e-12
            )
            t, s = t_open, piece.y[:, -1]
        else:
            hit = lambda t, s, h=value: -s[2] - h  # noqa: E731
            hit.terminal, hit.direction = True, -1
            piece = solve_ivp(
                make(lambda t, s, o=opened: o), (t, 1e4), s, events=hit, rtol=1e-12, atol=1e-12
            )
            t, s = piece.t_events[0][0], piece.y_events[0][0]
        opened += cda
    ground = lambda t, s: s[2]  # noqa: E731
    ground.terminal, ground.direction = True, 1
    last = solve_ivp(
        make(lambda t, s, o=opened: o), (t, 1e4), s, events=ground, rtol=1e-12, atol=1e-12
    )
    return last.t_events[0][0], last.y_events[0][0][0:2], last.y_events[0][0][3:6]


@pytest.mark.parametrize(
    ("chutes", "reference"),
    [
        ([_chute(1.5, delay=2.0)], [(1.5, "delay", 2.0)]),
        ([_chute(1.5)], [(1.5, "delay", 0.0)]),
        ([_chute(1.5, "height", height=150.0)], [(1.5, "height", 150.0)]),
        (
            [_chute(0.4, delay=1.0), _chute(2.5, "height", height=120.0)],
            [(0.4, "delay", 1.0), (2.5, "height", 120.0)],
        ),
    ],
    ids=["apogee-delay", "apogee", "height", "drogue-and-main"],
)
def test_the_landing_agrees_with_an_independent_integration(chutes, reference) -> None:
    vel0, wind = (12.0, 5.0, -140.0), (-3.0, 2.0, 0.0)
    result = _fly(_state(vel0), chutes, wind=wind)
    t_land, pos, _ = _reference(vel0, reference, wind)
    landing = result.landings[0]
    assert landing is not None
    assert landing.time == pytest.approx(t_land, abs=1e-6)
    assert landing.north == pytest.approx(pos[0], abs=1e-5)
    assert landing.east == pytest.approx(pos[1], abs=1e-5)


def test_several_events_in_one_coarse_step_are_still_exact() -> None:
    """With 2 s steps the apogee, the drogue (no delay), the main and the touch-down fall into
    only a handful of steps: each is located within its step."""
    vel0, wind = (12.0, 5.0, -140.0), (-3.0, 2.0, 0.0)
    chutes = [_chute(0.4), _chute(2.5, "height", height=120.0)]
    result = _fly(_state(vel0), chutes, wind=wind, dt=2.0)
    t_land, pos, _ = _reference(vel0, [(0.4, "delay", 0.0), (2.5, "height", 120.0)], wind)
    # 2 s RK4 steps: the pieces between events are the error, not the event times
    assert result.landings[0].time == pytest.approx(t_land, abs=5e-4)
    assert result.landings[0].north == pytest.approx(pos[0], abs=5e-3)
    assert len(_times(result, "parachute_open")) == 2


def test_an_apogee_delay_longer_than_the_rest_of_the_fall_never_opens() -> None:
    result = _fly(_state((0.0, 0.0, -50.0)), [_chute(1.5, delay=500.0)], body_cda=0.0)
    assert not _times(result, "parachute_open")
    assert result.landings[0].speed == pytest.approx(50.0, abs=1e-9)


def test_a_height_trigger_already_passed_at_the_start_does_not_open() -> None:
    """Starting below the opening height and falling: the height is never crossed downward."""
    y0 = _state((0.0, 0.0, 10.0), pos=(0.0, 0.0, -50.0))
    result = _fly(y0, [_chute(1.5, "height", height=100.0)], body_cda=0.0)
    assert not _times(result, "parachute_open")
    assert result.landings[0] is not None


def test_the_opening_events_are_recorded_in_order() -> None:
    result = _fly(
        _state((0.0, 0.0, -140.0)), [_chute(0.4, delay=1.0), _chute(2.5, "height", height=120.0)]
    )
    t_apogee = _times(result, "apogee")[0]
    drogue, main = _times(result, "parachute_open")
    assert drogue == pytest.approx(t_apogee + 1.0, abs=1e-9)
    assert drogue < main < result.landings[0].time
    height = result.trajectory.altitude[0] - FRAME.elevation
    assert np.interp(main, result.trajectory.t, height) == pytest.approx(120.0, abs=0.05)


def test_a_height_below_the_apogee_never_reached_leaves_the_canopy_shut() -> None:
    result = _fly(_state((0.0, 0.0, -10.0)), [_chute(1.5, "height", height=500.0)], body_cda=0.0)
    assert not _times(result, "parachute_open")
    assert result.landings[0].speed == pytest.approx(10.0, abs=1e-9)


# -- ensembles -----------------------------------------------------------------------------------


def test_an_ensemble_of_mixed_members_equals_the_single_runs() -> None:
    vels = [(0.0, 0.0, -60.0), (8.0, 3.0, -140.0), (0.0, 0.0, -150.0), (-5.0, 1.0, -25.0)]
    chutes = [_chute(1.5, delay=1.5)]
    together = _fly(
        np.vstack([_state(v) for v in vels]), chutes, wind=(2.0, 1.0, 0.0), t_end=100.0, dt=0.05
    )
    for i, v in enumerate(vels):
        alone = _fly(_state(v), chutes, wind=(2.0, 1.0, 0.0), t_end=100.0, dt=0.05)
        k = alone.trajectory.t.shape[0]
        np.testing.assert_array_equal(together.trajectory.y[i, :k], alone.trajectory.y[0])
        assert together.landings[i] == alone.landings[0]
        assert _times(together, "parachute_open", i) == _times(alone, "parachute_open")


# -- stiffness -----------------------------------------------------------------------------------


def _opening_speed_curve(v0: float, mass: float, cda: float, t: np.ndarray) -> np.ndarray:
    """Downward speed `t` seconds after opening a canopy at speed `v0` (vertical, no wind): the
    exact solution of `dv/dt = g - k v^2`."""
    v_t = _terminal_speed(mass, cda)
    if v0 >= v_t:
        return v_t / np.tanh(G * t / v_t + np.arctanh(v_t / v0))
    return v_t * np.tanh(G * t / v_t + np.arctanh(v0 / v_t))


@pytest.mark.parametrize(
    ("mass", "cda", "speed", "step"),
    [
        (25.0, 1.5, 30.0, 0.01),
        (25.0, 1.5, 150.0, 0.01),
        (25.0, 1.5, 400.0, 0.01),  # a late opening at high speed
        (0.5, 1.5, 150.0, 0.01),  # light: a plain RK4 step (lambda dt = 5.4) would blow up
        (25.0, 1.5, 150.0, 0.1),  # a coarse grid
    ],
)
def test_an_instant_opening_is_stable_and_follows_the_exact_solution(
    mass, cda, speed, step
) -> None:
    # Fall from rest in vacuum and open at 150 m, where the speed has reached `speed`.
    height = 150.0
    drop = height + speed**2 / (2 * G)
    y0 = _state((0.0, 0.0, 0.0), pos=(0.0, 0.0, -drop), mass=mass)
    result = _fly(y0, [_chute(cda, "height", height=height)], t_end=200.0, dt=step, body_cda=0.0)
    (t_open,) = _times(result, "parachute_open")
    traj = result.trajectory
    landed = result.landings[0].time
    live = (traj.t > t_open) & (traj.t < landed)  # after touch-down the member rests
    speeds = traj.y[0, live, 5]
    assert np.all(np.isfinite(speeds)) and np.all(speeds > 0.0)
    assert np.all(np.diff(speeds[: int(2 / step)]) <= 1e-9)  # decays monotonically, no ringing
    expected = _opening_speed_curve(speed, mass, cda, traj.t[live] - t_open)
    np.testing.assert_allclose(traj.y[0, live, 5], expected, rtol=1e-4)


def test_a_hopelessly_stiff_opening_is_refused_not_returned_wrong() -> None:
    y0 = _state((0.0, 0.0, 0.0), pos=(0.0, 0.0, -5000.0), mass=1e-4)
    with pytest.raises(ModelError, match="stiff"):
        _fly(y0, [_chute(10.0, "height", height=100.0)], t_end=300.0, body_cda=0.0)
