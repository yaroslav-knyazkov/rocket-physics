"""Flight of the point mass with the launch rail in `(s, s_dot, m)` (architecture-eci-frames
§6.5, §6.6, §10). The reference solutions are written independently of the library's equations
(closed forms, or scipy `solve_ivp` on hand-written ODEs). Axes are North, East, Down.
"""

from __future__ import annotations

import json
import math

import numpy as np
import pytest
from scipy.integrate import solve_ivp
from scipy.optimize import brentq
from tolerances import POINT_LANDING_POSITION, POINT_LANDING_TIME

from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.simulations.flight import run_flight
from rocket_physics.types.frames import LaunchFrame

G = 9.80665
FRAME = LaunchFrame(earth="flat", latitude=39.0, elevation=160.0)

T_SAMPLES = np.array([0.0, 0.012, 0.052, 0.159, 2.198, 2.514, 3.021, 3.104, 3.273, 3.3])
F_SAMPLES = np.array(
    [0.0, 1582.739, 1365.5, 1278.04, 990.27, 719.427, 239.809, 160.813, 107.209, 0.0]
)
DRY, PROP, BURN = 6.937, 1.567, 3.3
RHO, S_REF, CD = 1.2063, 0.005026548245743669, 0.5
RAIL_L = 12.0


class _FlatGravity:
    def magnitude(self, altitude: np.ndarray) -> np.ndarray:
        return np.full_like(np.asarray(altitude, dtype=float), G)

    def direction(self, position: np.ndarray) -> np.ndarray:
        return np.array([0.0, 0.0, 1.0])


def _thrust(t: float) -> np.ndarray:
    return np.asarray(np.interp(t, T_SAMPLES, F_SAMPLES))


def _drag(t: float, altitude: np.ndarray, speed: np.ndarray) -> np.ndarray:
    return 0.5 * RHO * np.asarray(speed) ** 2 * S_REF * CD


def _mdot(t: float) -> float:
    return PROP / BURN if t < BURN else 0.0


def _no_drag(t: float, altitude: np.ndarray, speed: np.ndarray) -> float:
    return 0.0


def _grid(dt: float, t_end: float) -> np.ndarray:
    return np.linspace(0.0, t_end, int(round(t_end / dt)) + 1)


def _y0(*, mass: float = DRY + PROP, pos=(0.0, 0.0, 0.0), vel=(0.0, 0.0, 0.0), n: int = 1):
    return np.tile(np.concatenate([pos, vel, [mass]]), (n, 1))


def _run(
    t_grid: np.ndarray,
    *,
    elevation: float = 84.0,
    azimuth: float = 133.0,
    y0: np.ndarray | None = None,
    rail_length: float | None = RAIL_L,
    thrust=_thrust,
    drag=_drag,
    mdot=_mdot,
    **kwargs,
):
    y0 = _y0() if y0 is None else y0
    rail = np.tile(rail_direction_ned(elevation, azimuth), (y0.shape[0], 1))
    return run_flight(
        FRAME,
        y0,
        t_grid,
        rail_direction=rail,
        rail_length=rail_length,
        gravity=_FlatGravity(),
        thrust=thrust,
        drag=drag,
        mass_flow_rate=mdot,
        **kwargs,
    )


def _pos(result) -> np.ndarray:
    return result.trajectory.y[..., 0:3]


def _vel(result) -> np.ndarray:
    return result.trajectory.y[..., 3:6]


def _mass(result) -> np.ndarray:
    return result.trajectory.y[..., 6]


# -- independent reference: scipy, rail then free flight ----------------------------------------


def reference_flight(t_end: float, *, elevation: float, azimuth: float = 133.0):
    """Hand-written ODEs: along the rail until `s = L`, then the gravity-and-drag flight with the
    axis along the velocity. Returns release time, exit speed, and a dense `solution(t)` of
    `(pos, vel)` after release; mass follows the linear burn."""
    el, az = math.radians(elevation), math.radians(azimuth)
    e = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), -math.sin(el)])

    def mass_at(t: float) -> float:
        return DRY + PROP - PROP * min(t, BURN) / BURN

    def rail(t, u):  # u = [s, sdot]
        s, sdot = u
        along = _thrust(t) - _drag(t, 0.0, abs(sdot)) * np.sign(sdot)
        accel = along / mass_at(t) + G * e[2]  # e[2] = -sin(elevation): Down component
        if sdot <= 0.0 and s <= 0.0 and accel <= 0.0:
            return [0.0, 0.0]
        return [sdot, accel]

    def cleared(t, u):
        return u[0] - RAIL_L

    cleared.terminal = True
    cleared.direction = 1
    first = solve_ivp(
        rail, (0.0, 30.0), [0.0, 0.0], events=cleared, rtol=1e-12, atol=1e-13, max_step=1e-3
    )
    t_rel = float(first.t_events[0][0])
    v_rel = float(first.y_events[0][0][1])

    def free(t, u):
        vel = u[3:6]
        speed = np.linalg.norm(vel)
        axis = vel / speed
        force = (_thrust(t) - _drag(t, 0.0, speed)) * axis + mass_at(t) * G * np.array([0, 0, 1.0])
        return np.concatenate([vel, force / mass_at(t)])

    u0 = np.concatenate([RAIL_L * e, v_rel * e])
    breakpoints = [b for b in T_SAMPLES if t_rel < b < t_end]
    t_prev, u_prev = t_rel, u0
    pieces = []
    for t_next in [*breakpoints, t_end]:  # restart at every kink of the thrust curve
        piece = solve_ivp(
            free, (t_prev, t_next), u_prev, rtol=1e-12, atol=1e-13, max_step=0.1, dense_output=True
        )
        pieces.append(piece)
        t_prev, u_prev = t_next, piece.y[:, -1]
    return t_rel, v_rel, pieces


def reference_landing(*, elevation: float, azimuth: float = 133.0) -> tuple[float, np.ndarray]:
    """Time and position (North, East, Down) where the reference flight comes back to the pad
    altitude after apogee."""
    _, _, pieces = reference_flight(60.0, elevation=elevation, azimuth=azimuth)
    for piece in pieces:
        t0, t1 = float(piece.t[0]), float(piece.t[-1])
        if piece.sol(t0)[2] < 0.0 <= piece.sol(t1)[2]:
            t_land = brentq(lambda t: piece.sol(t)[2], t0, t1, xtol=1e-12)
            return t_land, piece.sol(t_land)[0:3]
    raise ValueError("the reference flight never lands")


def _landing(result) -> tuple[float, np.ndarray]:
    """Time and position (North, East, Down) of the touch-down the run reports."""
    landing = result.landings[0]
    return landing.time, np.array([landing.north, landing.east, 0.0])


def _reference_at(pieces, t: float) -> np.ndarray:
    for piece in pieces:
        if piece.t[0] <= t <= piece.t[-1]:
            return piece.sol(t)
    raise ValueError(t)


# -- hold-down, short burst, permanent release ----------------------------------------------------


def test_vehicle_is_held_exactly_at_rest_while_thrust_is_below_weight() -> None:
    delayed = lambda t: np.asarray(0.0 if t < 0.5 else 400.0)  # noqa: E731
    result = _run(_grid(0.01, 1.0), thrust=delayed, drag=_no_drag, mdot=lambda t: 0.1)
    held = result.trajectory.t < 0.5 - 1e-9
    np.testing.assert_array_equal(_pos(result)[0][held], 0.0)
    np.testing.assert_array_equal(_vel(result)[0][held], 0.0)
    assert _mass(result)[0][held][-1] < _mass(result)[0][0]  # propellant burns on the pad
    assert np.linalg.norm(_vel(result)[0, -1]) > 0.0  # and it leaves once thrust exceeds weight


def test_vehicle_never_leaves_the_pad_when_thrust_never_exceeds_weight() -> None:
    result = _run(
        _grid(0.01, 3.0), thrust=lambda t: np.asarray(10.0), drag=_no_drag, mdot=lambda t: 0.0
    )
    np.testing.assert_array_equal(_pos(result), 0.0)
    np.testing.assert_array_equal(_vel(result), 0.0)
    assert "rail_exit_speed" not in result.metrics  # it never left the rail


def test_vehicle_cannot_slide_below_the_pad_after_a_short_burst() -> None:
    burst = lambda t: np.asarray(2000.0 if t < 0.05 else 0.0)  # noqa: E731
    result = _run(
        _grid(0.005, 3.0), elevation=90.0, thrust=burst, drag=_no_drag, mdot=lambda t: 0.0
    )
    altitude = result.trajectory.altitude[0]
    assert altitude.max() > FRAME.elevation + 0.01  # it did lift off
    assert altitude.min() >= FRAME.elevation - 1e-12
    assert altitude[-1] == pytest.approx(FRAME.elevation, abs=1e-12)
    np.testing.assert_array_equal(_vel(result)[0, -1], 0.0)


def test_release_is_permanent_a_vehicle_returning_through_the_pad_is_not_recaptured() -> None:
    """Vertical, vacuum, no thrust, 10 m/s up, 1 m rail: the whole flight is the exact parabola,
    through release and down past the pad."""
    t = _grid(0.01, 4.0)
    result = _run(
        t,
        elevation=90.0,
        y0=_y0(mass=5.0, vel=(0.0, 0.0, -10.0)),
        rail_length=1.0,
        thrust=lambda t: 0.0,
        drag=_no_drag,
        mdot=lambda t: 0.0,
    )
    landing = result.landings[0]
    assert landing is not None  # it came back down through the pad and stopped there
    flying = result.trajectory.t < landing.time
    t = result.trajectory.t[flying]
    np.testing.assert_allclose(
        result.trajectory.altitude[0, flying],
        FRAME.elevation + 10.0 * t - 0.5 * G * t**2,
        atol=1e-9,
    )
    assert landing.speed == pytest.approx(math.sqrt(100.0 - 2 * G * 0.0), rel=1e-9)
    assert result.metrics["rail_exit_speed"] == pytest.approx(math.sqrt(100.0 - 2 * G), rel=1e-9)


@pytest.mark.parametrize("dt", [0.1, 0.05, 0.013])
def test_rail_exit_speed_is_exact_regardless_of_step_size(dt: float) -> None:
    """Constant thrust, no drag, no mass flow: `v_exit = sqrt(2 a L)`; the release instant is
    found inside the step."""
    thrust, mass = 200.0, 5.0
    accel = thrust / mass - G * math.sin(math.radians(84.0))
    result = _run(
        np.arange(0.0, 2.0, dt),
        y0=_y0(mass=mass),
        thrust=lambda t: np.asarray(thrust),
        drag=_no_drag,
        mdot=lambda t: 0.0,
    )
    assert result.metrics["rail_exit_speed"] == pytest.approx(
        math.sqrt(2 * accel * RAIL_L), rel=1e-9
    )


def test_airborne_initial_state_is_not_captured_by_the_rail() -> None:
    """A rocket that starts in the air with a rail length given flies exactly as without a rail."""
    y0 = _y0(mass=5.0, pos=(10.0, 0.0, -1000.0), vel=(0.0, 0.0, -50.0))
    kwargs = dict(thrust=lambda t: 0.0, mdot=lambda t: 0.0, y0=y0, elevation=90.0)
    with_rail = _run(_grid(0.01, 5.0), **kwargs)
    without_rail = _run(_grid(0.01, 5.0), rail_length=None, **kwargs)
    np.testing.assert_array_equal(with_rail.trajectory.y, without_rail.trajectory.y)


def test_a_member_that_never_was_on_the_rail_has_no_rail_exit_speed() -> None:
    """Airborne start: the last speed (50 m/s and more) is not a rail exit speed."""
    y0 = _y0(mass=5.0, pos=(0.0, 0.0, -1000.0), vel=(0.0, 0.0, -50.0))
    result = _run(_grid(0.01, 2.0), y0=y0, elevation=90.0, thrust=lambda t: 0.0)
    assert "rail_exit_speed" not in result.metrics


def test_rail_exit_speed_of_an_ensemble_ignores_the_member_that_was_never_on_the_rail() -> None:
    y0 = np.vstack([_y0(), _y0(pos=(0.0, 0.0, -1000.0), vel=(0.0, 0.0, -300.0))])
    both = _run(_grid(0.01, 5.0), y0=y0)
    single = _run(_grid(0.01, 5.0), y0=y0[:1])
    assert both.metrics["rail_exit_speed"] == single.metrics["rail_exit_speed"]


@pytest.mark.parametrize("bad", [0.0, -1.0, float("nan"), float("inf")])
def test_a_rail_length_that_is_not_positive_and_finite_is_rejected(bad: float) -> None:
    with pytest.raises(ConfigError):
        _run(_grid(0.01, 1.0), rail_length=bad)


# -- independent reference, ensemble, step hook ---------------------------------------------------


def test_flight_matches_an_independent_scipy_integration() -> None:
    t_end = 10.0
    t_rel, v_rel, pieces = reference_flight(t_end, elevation=84.0)
    result = _run(_grid(0.00125, t_end))
    final = _reference_at(pieces, t_end)
    assert result.metrics["rail_exit_speed"] == pytest.approx(v_rel, rel=1e-6)
    np.testing.assert_allclose(_pos(result)[0, -1], final[0:3], atol=2e-3)
    np.testing.assert_allclose(_vel(result)[0, -1], final[3:6], atol=2e-3)
    assert t_rel > 0.05


def test_the_error_against_scipy_shrinks_with_the_step_size() -> None:
    t_end = 10.0
    _, _, pieces = reference_flight(t_end, elevation=84.0)
    final = _reference_at(pieces, t_end)[0:3]
    errors = [
        np.linalg.norm(_pos(_run(_grid(dt, t_end)))[0, -1] - final) for dt in (0.02, 0.005, 0.00125)
    ]
    assert errors[2] < errors[1] < errors[0]
    assert errors[2] < 5e-3


def test_the_downrange_direction_follows_the_rail_azimuth() -> None:
    result = _run(_grid(0.01, 10.0))
    north, east = _pos(result)[0, -1, 0:2]
    assert math.atan2(east, north) == pytest.approx(math.radians(133.0), abs=1e-9)
    np.testing.assert_allclose(result.trajectory.aux["axis_azimuth"][0, 0], math.radians(133.0))


def test_ensemble_members_are_independent_one_held_one_released() -> None:
    y0 = np.vstack([_y0(mass=DRY + PROP), _y0(mass=300.0)])
    t = _grid(0.01, 5.0)
    both = _run(t, y0=y0)
    for member in (0, 1):
        single = _run(t, y0=y0[member : member + 1])
        np.testing.assert_array_equal(both.trajectory.y[member], single.trajectory.y[0])
    np.testing.assert_array_equal(_pos(both)[1], 0.0)  # the heavy one never moves
    assert both.trajectory.altitude[0, -1] > FRAME.elevation + 100.0


def test_n_identical_members_yield_n_identical_trajectories() -> None:
    result = _run(_grid(0.01, 3.0), y0=_y0(n=20))
    for member in range(1, 20):
        np.testing.assert_array_equal(result.trajectory.y[member], result.trajectory.y[0])


def test_step_index_is_constant_across_the_stages_of_a_step_and_counts_steps() -> None:
    calls: list[tuple[float, int]] = []

    def record(t, step, pos, vel, mass, air) -> np.ndarray:
        calls.append((t, step))
        return np.zeros((pos.shape[0], 3))

    y0 = _y0(mass=5.0, pos=(0.0, 0.0, -500.0), vel=(0.0, 0.0, -20.0))
    _run(_grid(0.1, 0.5), y0=y0, rail_length=None, extra_forces=(record,), thrust=lambda t: 0.0)
    steps = [step for _, step in calls]
    assert steps == [step for step in range(5) for _ in range(4)]
    # last stage of step k and first stage of step k+1 share the instant t but not the step index
    assert calls[3][0] == pytest.approx(calls[4][0]) and calls[3][1] != calls[4][1]


def test_a_constant_sideways_extra_force_is_taken_by_the_rail_and_refused_after_it() -> None:
    """Vertical rail, vacuum, no thrust: a constant 2 N force towards East does nothing on the rail
    (the rail reaction takes it), but the point mass takes only axial forces, so after release the
    flight refuses it."""
    east = lambda t, step, pos, vel, mass, air: np.tile([0.0, 2.0, 0.0], (pos.shape[0], 1))  # noqa: E731

    def fly(rail_length: float, t_end: float):
        return _run(
            _grid(0.01, t_end),
            elevation=90.0,
            y0=_y0(mass=5.0, vel=(0.0, 0.0, -10.0)),
            rail_length=rail_length,
            thrust=lambda t: 0.0,
            drag=_no_drag,
            mdot=lambda t: 0.0,
            extra_forces=(east,),
        )

    t_release = (10.0 - math.sqrt(100.0 - 2 * G * 1.0)) / G
    on_rail = fly(1.0, t_release / 2)  # still on the rail at the end of the grid
    np.testing.assert_array_equal(_pos(on_rail)[0, :, 1], 0.0)
    with pytest.raises(ModelError, match="along its axis"):
        fly(1.0, 4.0)


def test_vertical_descent_with_drag_matches_the_closed_form() -> None:
    """From rest in the air, no thrust: with `D = k v^2`, the distance fallen is
    `(m/k) ln cosh(t sqrt(g k / m))` -- drag opposes the downward motion, so `v` stays bounded."""
    mass = 5.0
    k = 0.5 * RHO * S_REF * CD
    t = _grid(0.01, 20.0)
    result = _run(
        t,
        elevation=90.0,
        y0=_y0(mass=mass, pos=(0.0, 0.0, -3000.0)),
        rail_length=RAIL_L,
        thrust=lambda t: 0.0,
        mdot=lambda t: 0.0,
    )
    fallen = (mass / k) * np.log(np.cosh(t * math.sqrt(G * k / mass)))
    np.testing.assert_allclose(_pos(result)[0, :, 2], -3000.0 + fallen, atol=1e-6)
    terminal = math.sqrt(mass * G / k)
    assert _vel(result)[0, -1, 2] < terminal


# -- the result: provenance, accessors, rocket axis, metrics -----------------------------------


def test_result_carries_frame_accessors_and_the_rocket_axis() -> None:
    result = _run(_grid(0.01, 2.0))
    traj = result.trajectory
    assert traj.frame == FRAME
    np.testing.assert_allclose(traj.altitude, FRAME.elevation - _pos(result)[..., 2])
    # on the rail the axis is the rail direction; afterwards it follows the velocity
    elevation = traj.aux["axis_elevation"][0]
    assert elevation[0] == pytest.approx(math.radians(84.0))
    assert elevation[-1] == pytest.approx(traj.flight_path_angle[0, -1])
    assert traj.aux["axis_azimuth"][0, 0] == pytest.approx(math.radians(133.0))
    assert result.metrics["apogee"] == pytest.approx(traj.altitude.max())


def test_provenance_is_filled_in() -> None:
    result = _run(
        _grid(0.1, 1.0), seed=42, schema_version=7, model_selection={"gravity": "constant"}
    )
    provenance = result.provenance
    assert provenance.package_version
    assert provenance.schema_version == 7
    assert provenance.seed == 42
    assert provenance.model_selection == {"gravity": "constant"}
    assert provenance.integrator_name == "FixedStepRK4"
    assert provenance.step_size == pytest.approx(0.1)


def test_the_result_is_json_safe_and_has_the_new_layout() -> None:
    payload = json.loads(json.dumps(_run(_grid(0.1, 1.0)).to_dict()))
    assert payload["trajectory"]["layout"]["kind"] == "point"
    assert payload["trajectory"]["layout"]["fields"] == [["pos", 3], ["vel", 3], ["mass", 1]]


def test_apogee_stays_above_sea_level_and_apogee_agl_is_above_the_pad() -> None:
    result = _run(_grid(0.01, 60.0))
    assert result.metrics["apogee"] == pytest.approx(result.trajectory.altitude.max())
    assert result.metrics["apogee_agl"] == pytest.approx(result.metrics["apogee"] - 160.0)
    assert result.apogee_agl == (result.metrics["apogee_agl"],)


def test_the_landing_is_where_the_member_comes_to_rest_on_the_pad_altitude() -> None:
    result = _run(_grid(0.01, 60.0))
    landing = result.landings[0]
    assert landing is not None
    (event,) = [e for e in result.events.events if e.kind == "ground_impact"]
    assert landing.time == event.time
    rest = _pos(result)[0, -1]
    assert landing.north == rest[0] and landing.east == rest[1]
    assert result.trajectory.altitude[0, -1] == FRAME.elevation
    assert landing.ground_range == pytest.approx(math.hypot(landing.north, landing.east))


def test_a_member_that_has_not_landed_has_none() -> None:
    result = _run(_grid(0.01, 5.0), y0=_y0(n=2))
    assert result.landings == (None, None)


# -- against an independent scipy integration ----------------------------------------------------


@pytest.mark.parametrize("elevation", [45.0, 84.0, 89.0, 89.9, 89.998, 90.0])
def test_landing_matches_an_independent_scipy_integration(elevation: float) -> None:
    """Includes exactly 90 degrees and 89.998, where a flight-path-angle formulation is off by up
    to 0.015 s and 0.8 m at impact."""
    t_land, pos_land = reference_landing(elevation=elevation)
    t_new, pos_new = _landing(
        _run(_grid(0.01, 58.0 if elevation > 80.0 else 90.0), elevation=elevation)
    )
    assert t_new == pytest.approx(t_land, abs=POINT_LANDING_TIME.atol)
    np.testing.assert_allclose(pos_new, pos_land, rtol=0, atol=POINT_LANDING_POSITION.atol)


def test_a_vertical_rail_flight_stays_exactly_vertical_and_lands_on_the_pad() -> None:
    result = _run(_grid(0.01, 58.0), elevation=90.0)
    np.testing.assert_array_equal(_pos(result)[0, :, 0:2], 0.0)
    assert result.trajectory.downrange.max() == 0.0
