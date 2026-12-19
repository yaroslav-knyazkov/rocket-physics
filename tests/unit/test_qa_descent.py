"""QA of the descent stage: ground stop, flight events and the simplified parachute.

The tests under "defects" reproduce the defects D1-D5 found by QA (see
`dev/docs/qa-report-descent.md`); they were strict xfails until the defects were fixed.
Everything else is a guard on behaviour that was checked and is right.
"""

from __future__ import annotations

import math
import tomllib
from pathlib import Path

import numpy as np
import pytest
from flight_helpers import FlatGravity, G, run_along_rail
from scipy.integrate import solve_ivp

from rocket_physics import api
from rocket_physics.config.recovery import Parachute
from rocket_physics.config.scenario import Scenario
from rocket_physics.config.schema_version import CURRENT_SCHEMA_VERSION
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.errors import ModelError
from rocket_physics.metrics import impact as impact_metrics
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.wind.uniform import wind_vector
from rocket_physics.simulations.flight import run_flight
from rocket_physics.types.frames import LaunchFrame

DEMO = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"
RHO = 1.2
FRAME = LaunchFrame(earth="flat", latitude=39.0, elevation=100.0)


def _grid(t_end: float, dt: float) -> np.ndarray:
    return np.linspace(0.0, t_end, int(round(t_end / dt)) + 1)


def _chute(area: float = 1.0, open_at: str = "apogee", **kwargs) -> Parachute:
    return Parachute(drag_coefficient=1.0, area=area, open_at=open_at, **kwargs)  # type: ignore[arg-type]


def _fly(
    y0: np.ndarray,
    chutes: list[Parachute],
    *,
    t_end: float = 300.0,
    dt: float = 0.01,
    thrust=lambda t: 0.0,
    mass_flow_rate=lambda t: 0.0,
    body_cda: float = 0.01,
    extra_forces=(),
    burnout_time: float | None = None,
    rail_length: float | None = None,
):
    n = y0.shape[0]
    return run_flight(
        FRAME,
        y0,
        _grid(t_end, dt),
        rail_direction=np.tile(rail_direction_ned(90.0, 0.0), (n, 1)),
        rail_length=rail_length,
        gravity=FlatGravity(),
        thrust=thrust,
        drag=lambda t, h, v: 0.5 * RHO * body_cda * np.asarray(v) ** 2,
        mass_flow_rate=mass_flow_rate,
        parachutes=chutes,
        air_density=lambda h: np.full_like(np.asarray(h, dtype=float), RHO),
        extra_forces=extra_forces,
        burnout_time=burnout_time,
    )


def _up(speed: float, mass: float = 25.0, height: float = 0.0) -> np.ndarray:
    return np.array([[0.0, 0.0, -height, 0.0, 0.0, -speed, mass]])


def _kinds(result, member: int = 0) -> list[str]:
    return [e.kind for e in result.events.events if e.index == member]


def _times(result, kind: str, member: int = 0) -> list[float]:
    return [e.time for e in result.events.events if e.kind == kind and e.index == member]


# -- 1. end to end against an independent solve_ivp, through api.run_simulation -------------------

WIND = {
    "heights_m": [0.0, 100.0, 500.0, 2000.0],
    "speeds_m_s": [3.0, 8.0, 12.0, 15.0],
    "directions_from_deg": [270.0, 300.0, 250.0, 280.0],
}
DROGUE = {"drag_coefficient": 0.8, "area": 0.3, "open_at": "apogee", "delay": 1.0}
MAIN = {"drag_coefficient": 1.5, "area": 1.5, "open_at": "height", "height": 150.0}
THRUST_SCALE = 6.0


def _scenario(step: float) -> dict:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["integration"]["max_step"] = step
    data["site"]["rail_elevation"] = 84.0
    data["environment"]["atmosphere"] = {"name": "isa", "params": {}}
    data["environment"]["wind"] = {"name": "profile", "params": WIND}
    data["motor"]["thrust_curve"]["F"] = [
        f * THRUST_SCALE for f in data["motor"]["thrust_curve"]["F"]
    ]
    data["recovery"] = {"parachutes": [DROGUE, MAIN]}
    return data


def _reference_flight() -> dict:
    """The scenario above, integrated with DOP853 and root-finding events (ISA air from the
    library, everything else written out here)."""
    isa = Isa(IsaConfig())
    elevation = 100.0
    mass0, propellant, burn = 5.5, 0.5, 2.0
    t_samples = np.array([0.0, 0.5, 1.0, 1.5, 2.0])
    f_samples = np.array([100.0, 150.0, 150.0, 120.0, 0.0]) * THRUST_SCALE
    table = np.array(
        [wind_vector(s, d) for s, d in zip(WIND["speeds_m_s"], WIND["directions_from_deg"])]
    )

    def mass(t: float) -> float:
        return mass0 - propellant / burn * min(max(t, 0.0), burn)

    def air_wind(height: float) -> np.ndarray:
        return np.array([np.interp(height, WIND["heights_m"], table[:, i]) for i in range(3)])

    def rhs(t: float, y: np.ndarray, cd_area: float, on_rail: bool, axis: np.ndarray) -> np.ndarray:
        pos, vel = y[:3], y[3:6]
        v_rel = vel - air_wind(-pos[2])
        speed = float(np.linalg.norm(v_rel))
        v_hat = v_rel / speed if speed >= 1e-9 else np.zeros(3)
        rho = float(isa.state(np.array([elevation - pos[2]])).density[0])
        thrust_axis = axis if (on_rail or not v_hat.any()) else v_hat
        force = float(np.interp(t, t_samples, f_samples)) * thrust_axis
        force = force - 0.5 * rho * speed**2 * 0.02 * 0.3 * v_hat
        force = force - 0.5 * rho * cd_area * speed * v_rel
        force = force + mass(t) * G * np.array([0.0, 0.0, 1.0])
        return np.concatenate([vel, force / mass(t)])

    el, az = math.radians(84.0), math.radians(90.0)
    axis = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), -math.sin(el)])

    def on_rail_rhs(t: float, r: np.ndarray) -> list[float]:
        y = np.concatenate([r[0] * axis, r[1] * axis])
        accel = float(rhs(t, y, 0.0, True, axis)[3:6] @ axis)
        return [r[1], accel]

    def leave(t: float, r: np.ndarray) -> float:
        return r[0] - 3.0

    leave.terminal = True  # type: ignore[attr-defined]
    tight = {"rtol": 1e-12, "atol": 1e-12, "method": "DOP853"}
    rail = solve_ivp(on_rail_rhs, [0.0, 20.0], [0.0, 0.0], events=leave, **tight)
    s, speed_rail = rail.y_events[0][0]
    out = {"rail_exit": float(rail.t_events[0][0])}

    def apogee(t: float, y: np.ndarray, *_: object) -> float:
        return y[5]

    apogee.terminal = True  # type: ignore[attr-defined]
    apogee.direction = 1  # type: ignore[attr-defined]
    y = np.concatenate([s * axis, speed_rail * axis])
    free = solve_ivp(
        lambda t, y: rhs(t, y, 0.0, False, axis), [out["rail_exit"], 2.0], y, events=apogee, **tight
    )
    assert not free.t_events[0].size  # still climbing at burnout
    free = solve_ivp(
        lambda t, y: rhs(t, y, 0.0, False, axis),
        [2.0, 100.0],
        free.y[:, -1],
        events=apogee,
        **tight,
    )
    t_apogee, y_apogee = float(free.t_events[0][0]), free.y_events[0][0]
    t_drogue = t_apogee + DROGUE["delay"]
    drogue = DROGUE["drag_coefficient"] * DROGUE["area"]
    main = MAIN["drag_coefficient"] * MAIN["area"]
    coast = solve_ivp(
        lambda t, y: rhs(t, y, 0.0, False, axis), [t_apogee, t_drogue], y_apogee, **tight
    )

    def main_height(t: float, y: np.ndarray, *_: object) -> float:
        return -y[2] - MAIN["height"]

    main_height.terminal = True  # type: ignore[attr-defined]
    main_height.direction = -1  # type: ignore[attr-defined]
    down = solve_ivp(
        lambda t, y: rhs(t, y, drogue, False, axis),
        [t_drogue, 400.0],
        coast.y[:, -1],
        events=main_height,
        **tight,
    )
    t_main = float(down.t_events[0][0])

    def ground(t: float, y: np.ndarray, *_: object) -> float:
        return -y[2]

    ground.terminal = True  # type: ignore[attr-defined]
    ground.direction = -1  # type: ignore[attr-defined]
    final = solve_ivp(
        lambda t, y: rhs(t, y, drogue + main, False, axis),
        [t_main, 400.0],
        down.y_events[0][0],
        events=ground,
        **tight,
    )
    landing = final.y_events[0][0]
    out.update(
        apogee=t_apogee,
        drogue=t_drogue,
        main=t_main,
        land=float(final.t_events[0][0]),
        north=float(landing[0]),
        east=float(landing[1]),
        speed=float(np.linalg.norm(landing[3:6])),
    )
    return out


def test_a_two_canopy_flight_in_isa_air_and_a_sheared_wind_matches_solve_ivp_end_to_end() -> None:
    reference = _reference_flight()
    result = api.run_simulation("flight", _scenario(0.01))
    assert _kinds(result) == [
        "rail_exit",
        "burnout",
        "apogee",
        "parachute_open",
        "parachute_open",
        "ground_impact",
    ]
    rail, _, apogee, drogue, main, land = (e.time for e in result.events.events)
    assert rail == pytest.approx(reference["rail_exit"], abs=1e-5)
    # The ascent has a first-order error in the step that predates this stage (0.5 ms at 0.01 s).
    assert apogee == pytest.approx(reference["apogee"], abs=2e-3)
    assert drogue - apogee == pytest.approx(DROGUE["delay"], abs=1e-9)  # exact: delay after apogee
    assert main == pytest.approx(reference["main"], abs=2e-3)
    landing = result.landings[0]
    assert landing is not None and landing.time == land
    assert landing.time == pytest.approx(reference["land"], abs=5e-3)
    assert landing.north == pytest.approx(reference["north"], abs=0.05)
    assert landing.east == pytest.approx(reference["east"], abs=0.05)
    assert landing.speed == pytest.approx(reference["speed"], abs=5e-3)


# -- 2. the old trajectory before touch-down is the new one before touch-down ---------------------


def test_the_ascent_of_the_demo_flight_is_what_the_previous_code_gave() -> None:
    """Frozen from the code before this stage (main at 9fc0f0c), demo scenario, step 0.01: the
    samples before touch-down agree to 1e-13, so only the landing reading changed."""
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    result = api.run_simulation("flight", data)
    assert result.metrics["apogee"] == pytest.approx(158.74900851931102, rel=1e-12)
    assert result.metrics["rail_exit_speed"] == pytest.approx(10.008529883980088, rel=1e-12)
    assert _times(result, "rail_exit")[0] == pytest.approx(0.6863548557035, abs=1e-9)
    assert _kinds(result) == ["rail_exit", "burnout", "apogee", "ground_impact"]
    # The demo is 3 members' worth of nothing: a single member, so its last sample is at rest.
    assert result.trajectory.y[0, -1, 5] == 0.0


# -- 3. edge cases that hold ---------------------------------------------------------------------


def test_apogee_and_touchdown_of_a_vacuum_throw_are_found_with_steps_longer_than_the_flight() -> (
    None
):
    for dt in (1.0, 20.0, 100.0):
        result = _fly(_up(100.0, height=0.0), [], t_end=100.0, dt=dt, body_cda=0.0)
        assert _times(result, "apogee")[0] == pytest.approx(100.0 / G, abs=1e-9)
        landing = result.landings[0]
        assert landing is not None
        assert landing.time == pytest.approx(200.0 / G, abs=1e-9)
        assert landing.speed == pytest.approx(100.0, abs=1e-9)


def test_apogee_and_a_canopy_during_the_burn_are_events_in_time_order() -> None:
    weight = 25.0 * G
    result = _fly(
        _up(30.0),
        [_chute(1.0)],
        t_end=60.0,
        thrust=lambda t: 0.6 * weight if t < 10.0 else 0.0,
        burnout_time=10.0,
    )
    assert _kinds(result) == ["apogee", "parachute_open", "burnout", "ground_impact"]
    times = [e.time for e in result.events.events]
    assert times == sorted(times)
    assert np.isfinite(result.trajectory.y).all()
    assert times[0] < 10.0  # apogee while the motor still burns
    assert result.landings[0] is not None


def test_two_canopies_at_apogee_both_open_at_the_apogee_time_and_their_drags_add() -> None:
    both = _fly(_up(100.0), [_chute(1.0), _chute(1.0)])
    single = _fly(_up(100.0), [_chute(2.0)])
    assert _kinds(both) == ["apogee", "parachute_open", "parachute_open", "ground_impact"]
    apogee = _times(both, "apogee")[0]
    assert _times(both, "parachute_open") == [apogee, apogee]
    assert both.landings[0].speed == pytest.approx(single.landings[0].speed, rel=1e-6)


def test_a_run_that_ends_before_the_landing_has_no_impact_and_no_late_burnout() -> None:
    result = _fly(_up(100.0), [], t_end=3.0, burnout_time=5.0)
    assert result.landings == (None,)
    assert "ground_impact" not in _kinds(result)
    assert "burnout" not in _kinds(result)  # burnout is after the end of the run
    assert result.trajectory.t[-1] == pytest.approx(3.0)


def test_a_member_held_on_the_rail_never_lands_while_another_one_does() -> None:
    y0 = np.zeros((2, 7))
    y0[:, 6] = 5.0
    y0[1, 5], y0[1, 2] = -30.0, -1.0
    result = _fly(y0, [], t_end=20.0, rail_length=2.0)
    assert result.landings[0] is None
    assert result.landings[1] is not None
    np.testing.assert_array_equal(result.trajectory.y[0, :, 0:6], 0.0)  # held on the pad
    assert _times(result, "ground_impact", 0) == []
    assert result.trajectory.t[-1] == pytest.approx(20.0)  # member 0 never lands: run goes on


def test_an_ensemble_with_a_stiff_member_differs_from_the_single_run_at_the_1e_7_level() -> None:
    """The piece count is the maximum over the live members, so a stiff member makes the others
    use more pieces too. Quantified by QA: 1e-7 m / 1e-7 m/s / 3e-9 s on the heavy member."""
    chutes = [_chute(1.5, "height", height=150.0)]

    def state(mass: float) -> np.ndarray:
        return np.array([[0.0, 0.0, -400.0, 0.0, 0.0, 0.0, mass]])

    together = _fly(np.vstack([state(0.5), state(25.0)]), chutes, t_end=200.0, body_cda=0.0)
    for i, mass in enumerate((0.5, 25.0)):
        alone = _fly(state(mass), chutes, t_end=200.0, body_cda=0.0)
        k = alone.trajectory.t.shape[0]
        np.testing.assert_allclose(together.trajectory.y[i, :k], alone.trajectory.y[0], atol=1e-6)
        assert together.landings[i].time == pytest.approx(alone.landings[0].time, abs=1e-7)
        assert together.landings[i].speed == pytest.approx(alone.landings[0].speed, abs=1e-7)


def test_random_extra_forces_stay_constant_over_a_step_when_the_step_is_cut_by_events() -> None:
    """A force drawn once per step (a function of the step index) is applied over the whole step
    even if a canopy opening cuts it into pieces: the landing agrees with `solve_ivp` run step by
    step with the same piecewise-constant force."""
    mass, dt, amp = 5.0, 0.05, 40.0

    def noise(step: int) -> float:
        return amp * math.sin(step * 12.9898 + 1.0)

    def extra(t: float, step: int, pos: np.ndarray, vel: np.ndarray) -> np.ndarray:
        force = np.zeros_like(pos)
        force[:, 1] = noise(step)
        return force

    chutes = [_chute(1.0, delay=1.0), _chute(2.0, "height", height=60.0)]
    result = _fly(
        _up(60.0, mass=mass), chutes, t_end=300.0, dt=dt, body_cda=0.0, extra_forces=(extra,)
    )
    landing = result.landings[0]
    assert landing is not None

    state = {"cds": 0.0, "f": 0.0}

    def rhs(t: float, y: np.ndarray) -> np.ndarray:
        drag = -0.5 * RHO * state["cds"] * np.linalg.norm(y[3:]) * y[3:]
        return np.concatenate([y[3:], np.array([0.0, state["f"] / mass, G]) + drag / mass])

    y, apogee_t, opened = np.array([0.0, 0.0, 0.0, 0.0, 0.0, -60.0]), None, [False, False]
    grid = _grid(300.0, dt)
    land = None
    for k in range(grid.shape[0] - 1):
        t, end = grid[k], grid[k + 1]
        state["f"] = noise(k)
        while t < end - 1e-15 and land is None:
            watched = ["ground"]
            events = [lambda _t, v: -v[2]]
            if apogee_t is None:
                watched.insert(0, "apogee")
                events.insert(0, lambda _t, v: v[5])
            else:
                if not opened[0]:
                    watched.insert(0, "drogue")
                    events.insert(0, lambda _t, v, a=apogee_t: _t - (a + 1.0))
            if not opened[1]:
                watched.insert(-1, "main")
                events.insert(-1, lambda _t, v: -v[2] - 60.0)
            for e in events:
                e.terminal = True  # type: ignore[attr-defined]
            events[watched.index("ground")].direction = -1  # type: ignore[attr-defined]
            if "apogee" in watched:
                events[watched.index("apogee")].direction = 1  # type: ignore[attr-defined]
            if "main" in watched:
                events[watched.index("main")].direction = -1  # type: ignore[attr-defined]
            if "drogue" in watched:
                events[watched.index("drogue")].direction = 1  # type: ignore[attr-defined]
            sol = solve_ivp(
                rhs, [t, end], y, events=events, rtol=1e-11, atol=1e-11, method="DOP853"
            )
            y, t = sol.y[:, -1], float(sol.t[-1])
            hit = [name for name, te in zip(watched, sol.t_events, strict=True) if te.size]
            if not hit:
                break
            if hit[0] == "apogee":
                apogee_t = t
            elif hit[0] == "drogue":
                opened[0] = True
                state["cds"] += 1.0
            elif hit[0] == "main":
                opened[1] = True
                state["cds"] += 2.0
            else:
                land = (t, y.copy())
        if land is not None:
            break
    assert land is not None
    assert landing.time == pytest.approx(land[0], abs=2e-5)
    assert landing.east == pytest.approx(land[1][1], abs=2e-5)
    assert landing.speed == pytest.approx(float(np.linalg.norm(land[1][3:])), abs=2e-5)


# -- 4. the config block --------------------------------------------------------------------------


def test_the_recovery_block_is_optional_and_does_not_change_the_schema_version() -> None:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    assert Scenario.validate(data).recovery is None  # an old v2 scenario is still valid
    data["recovery"] = {"parachutes": [DROGUE, MAIN]}
    scenario = Scenario.validate(data)
    assert scenario.schema_version == 2 == CURRENT_SCHEMA_VERSION
    assert scenario.recovery is not None and len(scenario.recovery.parachutes) == 2


# -- 5. results consumers ------------------------------------------------------------------------


def test_the_trajectory_may_be_shorter_than_the_grid_and_all_its_arrays_agree() -> None:
    result = api.run_simulation("flight", tomllib.loads(DEMO.read_text(encoding="utf-8")))
    trajectory = result.trajectory
    k = trajectory.t.shape[0]
    assert k < 6001  # the run stops at the ground, not at the 60 s grid
    assert trajectory.y.shape[1] == k
    assert all(v.shape == (1, k) for v in trajectory.aux.values())
    assert trajectory.altitude.min() >= 100.0 - 1e-12  # never below the pad


def test_the_public_impact_metric_reports_the_true_impact_speed_of_a_stopped_run() -> None:
    result = api.run_simulation("flight", tomllib.loads(DEMO.read_text(encoding="utf-8")))
    found = impact_metrics.impact(result.trajectory)
    assert found.speed[0] == pytest.approx(result.landings[0].speed, rel=1e-3)
    assert found.time[0] == pytest.approx(result.landings[0].time, abs=1e-3)


# -- 6. defects ----------------------------------------------------------------------------------


def test_two_canopies_at_the_same_height_both_open() -> None:
    same = [_chute(1.0, "height", height=150.0)] * 2
    result = _fly(_up(200.0, height=400.0), same)
    assert len(_times(result, "parachute_open")) == 2


def test_a_hop_off_the_rail_that_lands_inside_the_release_step_is_a_landing_not_a_fall() -> None:
    result = run_along_rail(
        _grid(0.5, 0.01), h0=100.0, speed0=0.03, mass=1.0, elevation=90.0, rail_length=1e-5
    )
    assert result.landings[0] is not None
    assert (result.trajectory.altitude >= 100.0 - 1e-12).all()  # never below the ground


def test_an_apogee_in_the_release_step_is_an_event_and_opens_the_apogee_canopy() -> None:
    result = run_along_rail(
        _grid(1.0, 0.1),
        h0=100.0,
        speed0=0.5,
        mass=1.0,
        elevation=90.0,
        rail_length=5e-4,
        parachutes=[_chute(1.0)],
        air_density=lambda h: np.full_like(np.asarray(h, dtype=float), RHO),
    )
    assert _times(result, "apogee") == pytest.approx([0.5 / G], abs=2e-3)
    assert len(_times(result, "parachute_open")) == 1


def test_a_canopy_opened_from_rest_in_the_air_on_a_coarse_step_is_stable_or_refused() -> None:
    mass, cda = 0.5, 10.0
    terminal = math.sqrt(2 * mass * G / (RHO * cda))
    try:
        result = _fly(_up(100.0, mass=mass), [_chute(cda)], t_end=1000.0, dt=1.0, body_cda=0.0)
    except ModelError:
        return  # refused with an error: acceptable
    landing = result.landings[0]
    assert landing is not None
    assert landing.speed < 5.0 * terminal  # observed: 3.2e7 m/s


def test_a_free_member_at_rest_on_the_pad_does_not_fall_through_the_ground() -> None:
    result = _fly(np.array([[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.0]]), [], t_end=2.0, body_cda=0.0)
    assert (result.trajectory.altitude >= 100.0 - 1e-12).all()


# -- 7. events at one instant, and the fixes around the defects ----------------------------------


def test_an_apogee_canopy_due_when_a_height_canopy_opens_opens_with_it() -> None:
    """Vacuum throw up at 100 m/s; the height canopy opens at 300 m on the way down, which takes
    `sqrt(2 (apogee - 300) / g)` after the apogee: the apogee canopy's delay is that, so both
    open at the same instant."""
    delay = math.sqrt(2 * (100.0**2 / (2 * G) - 300.0) / G)
    together = _fly(
        _up(100.0), [_chute(1.0, delay=delay), _chute(1.0, "height", height=300.0)], body_cda=0.0
    )
    reference = _fly(_up(100.0), [_chute(1.0, "height", height=300.0)] * 2, body_cda=0.0)
    opened = _times(together, "parachute_open")
    assert len(opened) == 2 and opened[0] == pytest.approx(opened[1], abs=1e-9)
    assert together.landings[0].speed == pytest.approx(reference.landings[0].speed, rel=1e-6)


def test_a_canopy_that_falls_due_at_touchdown_opens_there_before_the_impact_is_logged() -> None:
    result = _fly(_up(100.0), [_chute(1.0, delay=100.0 / G)], body_cda=0.0)
    assert _kinds(result) == ["apogee", "parachute_open", "ground_impact"]
    assert _times(result, "parachute_open")[0] == pytest.approx(
        _times(result, "ground_impact")[0], abs=1e-9
    )
    assert result.landings[0].speed == pytest.approx(100.0, abs=1e-6)  # no time to slow down


def test_a_member_on_the_pad_lifts_off_once_the_thrust_beats_the_weight_and_not_before() -> None:
    weight = 5.0 * G
    result = _fly(
        np.array([[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.0]]),
        [],
        t_end=60.0,
        dt=0.01,
        thrust=lambda t: 0.5 * weight if t < 1.0 else (3.0 * weight if t < 2.0 else 0.0),
        body_cda=0.0,
    )
    altitude, t = result.trajectory.altitude[0], result.trajectory.t
    assert (altitude[t < 0.99] == 100.0).all()  # held on the ground while thrust < weight
    assert altitude.max() > 100.0 + 10.0  # then it flies
    assert result.landings[0] is not None
    assert (altitude >= 100.0 - 1e-12).all()


def test_a_canopy_opened_from_rest_under_thrust_on_a_coarse_step_is_stable_or_refused() -> None:
    mass, cda, weight = 0.5, 10.0, 0.5 * G
    terminal = math.sqrt(2 * mass * (0.5 * G) / (RHO * cda))  # thrust holds half the weight up
    try:
        result = _fly(
            _up(10.0, mass=mass),
            [_chute(cda)],
            t_end=200.0,
            dt=1.0,
            thrust=lambda t: 0.5 * weight,
            body_cda=0.0,
        )
    except ModelError:
        return
    assert result.landings[0] is not None
    assert result.landings[0].speed < 5.0 * terminal


def test_a_canopy_too_stiff_for_any_step_is_refused_not_integrated_wrongly() -> None:
    with pytest.raises(ModelError, match="too stiff"):
        _fly(_up(100.0, mass=1e-6), [_chute(10.0)], t_end=1000.0, dt=1.0, body_cda=0.0)


def test_no_burnout_is_logged_for_a_member_that_landed_before_it() -> None:
    result = _fly(_up(10.0), [], t_end=60.0, burnout_time=30.0)
    assert result.landings[0] is not None and result.landings[0].time < 30.0
    assert "burnout" not in _kinds(result)


# -- 8. round 2: the fixes attacked ---------------------------------------------------------------


@pytest.mark.parametrize("gap", [5e-12, 2e-11])
def test_canopies_a_hair_apart_in_time_both_open_once_inside_and_outside_the_grouping(
    gap: float,
) -> None:
    """Two height canopies whose crossings are `gap` seconds apart (the grouping window is 1e-11 s):
    both open exactly once, in order, whether they are grouped or found one after the other."""
    apogee = 100.0**2 / (2 * G)

    def height_after_apogee(tau: float) -> float:
        return apogee - 0.5 * G * tau * tau

    chutes = [
        _chute(1.0, "height", height=height_after_apogee(10.0)),
        _chute(2.0, "height", height=height_after_apogee(10.0 + gap)),
    ]
    for dt in (0.5, 3.0):
        result = _fly(_up(100.0), chutes, t_end=100.0, dt=dt, body_cda=0.0)
        assert _kinds(result) == ["apogee", "parachute_open", "parachute_open", "ground_impact"]
        opened = _times(result, "parachute_open")
        assert opened[1] - opened[0] == pytest.approx(0.0, abs=1e-9)


def test_a_release_apogee_canopy_and_touchdown_in_one_coarse_step_stay_in_order_above_ground() -> (
    None
):
    """A 1 s step holds the rail exit, the apogee, the apogee canopy and the landing."""
    result = run_along_rail(
        _grid(6.0, 1.0),
        h0=100.0,
        mass=5.0,
        elevation=90.0,
        rail_length=0.02,
        thrust=lambda t: 150.0 if t < 0.05 else 0.0,
        parachutes=[_chute(3.0), _chute(8.0, "height", height=0.5)],
        air_density=lambda h: np.full_like(np.asarray(h, dtype=float), RHO),
    )
    assert _kinds(result) == ["rail_exit", "apogee", "parachute_open", "ground_impact"]
    assert result.landings[0] is not None and result.landings[0].time < 1.0
    assert result.trajectory.t.shape[0] == 2  # the run stopped after that one step
    assert (result.trajectory.altitude >= 100.0 - 1e-12).all()


def _light_body_flight(wind: float, dt: float, chute: Parachute, up: float = 10.0):
    air = np.array([0.0, wind, 0.0])
    return run_flight(
        FRAME,
        _up(up, mass=0.2),
        _grid(120.0, dt),
        rail_direction=np.tile(rail_direction_ned(90.0, 0.0), (1, 1)),
        rail_length=None,
        gravity=FlatGravity(),
        thrust=lambda t: 0.0,
        drag=lambda t, h, v: 0.0 * np.asarray(v),
        mass_flow_rate=lambda t: 0.0,
        parachutes=[chute],
        air_density=lambda h: np.full_like(np.asarray(h, dtype=float), RHO),
        air_velocity=lambda t, pos: np.broadcast_to(air, np.shape(pos)).copy(),
    )


def _light_body_reference(wind: float, up: float, mass: float, cds: float) -> tuple[float, float]:
    """Landing time and east position of the same flight, free up to the apogee, under the canopy
    after it (Radau, tight tolerances)."""
    air = np.array([0.0, wind, 0.0])

    def rhs(k: float):
        def f(t: float, y: np.ndarray) -> np.ndarray:
            rel = y[3:] - air
            return np.concatenate(
                [y[3:], np.array([0.0, 0.0, G]) - 0.5 * RHO * k * np.linalg.norm(rel) * rel / mass]
            )

        return f

    start = np.array([0.0, 0.0, 0.0, 0.0, 0.0, -up])
    peak = lambda t, y: y[5]  # noqa: E731
    peak.terminal, peak.direction = True, 1  # type: ignore[attr-defined]
    first = solve_ivp(rhs(0.0), [0.0, 50.0], start, events=peak, rtol=1e-12, atol=1e-12)
    ground = lambda t, y: y[2]  # noqa: E731
    ground.terminal, ground.direction = True, 1  # type: ignore[attr-defined]
    second = solve_ivp(
        rhs(cds),
        [first.t_events[0][0], 500.0],
        first.y_events[0][0],
        events=ground,
        rtol=1e-11,
        atol=1e-11,
        method="Radau",
    )
    return float(second.t_events[0][0]), float(second.y_events[0][0][1])


@pytest.mark.parametrize(("wind", "dt"), [(0.0, 0.3), (40.0, 1.0)])
def test_a_light_body_opening_from_rest_in_calm_and_strong_wind_matches_solve_ivp(
    wind: float, dt: float
) -> None:
    """Restarts of the stiffness check, on a 0.2 kg body under CdS = 5 m^2 (lambda dt of 5-25)."""
    result = _light_body_flight(wind, dt, _chute(5.0, delay=0.0))
    landing = result.landings[0]
    assert landing is not None
    t_ref, east_ref = _light_body_reference(wind, 10.0, 0.2, 5.0)
    assert landing.time == pytest.approx(t_ref, abs=1e-5)
    assert landing.east == pytest.approx(east_ref, abs=1e-4)
    assert _kinds(result) == ["apogee", "parachute_open", "ground_impact"]  # each event once


def test_a_stiff_step_that_is_restarted_gives_the_same_events_and_forces_each_run() -> None:
    """Random force drawn per step, light body, 0.5 s steps (the step is redone with more pieces):
    the run is repeatable, and agrees with `solve_ivp` run step by step with the same force."""
    mass, cds, dt, amp = 0.3, 4.0, 0.5, 1.5

    def noise(step: int) -> float:
        return amp * math.sin(step * 12.9898 + 1.0)

    def extra(t: float, step: int, pos: np.ndarray, vel: np.ndarray) -> np.ndarray:
        force = np.zeros_like(pos)
        force[:, 1] = noise(step)
        return force

    def fly():
        return _fly(
            _up(10.0, mass=mass),
            [_chute(cds)],
            t_end=40.0,
            dt=dt,
            body_cda=0.0,
            extra_forces=(extra,),
        )

    result, again = fly(), fly()
    assert result.landings[0] == again.landings[0]
    assert _kinds(result) == ["apogee", "parachute_open", "ground_impact"]
    landing = result.landings[0]
    assert landing is not None

    state = {"k": 0.0, "f": 0.0}

    def rhs(t: float, y: np.ndarray) -> np.ndarray:
        drag = -0.5 * RHO * state["k"] * np.linalg.norm(y[3:]) * y[3:]
        return np.concatenate([y[3:], np.array([0.0, state["f"] / mass, G]) + drag / mass])

    y, opened, land = np.array([0.0, 0.0, 0.0, 0.0, 0.0, -10.0]), False, None
    grid = _grid(40.0, dt)
    for k in range(grid.shape[0] - 1):
        t, end = float(grid[k]), float(grid[k + 1])
        state["f"] = noise(k)
        while t < end - 1e-15 and land is None:
            ground = lambda _t, v: -v[2]  # noqa: E731
            ground.terminal, ground.direction = True, -1  # type: ignore[attr-defined]
            watched = [ground]
            if not opened:
                peak = lambda _t, v: v[5]  # noqa: E731
                peak.terminal, peak.direction = True, 1  # type: ignore[attr-defined]
                watched.insert(0, peak)
            sol = solve_ivp(
                rhs, [t, end], y, events=watched, rtol=1e-11, atol=1e-11, method="Radau"
            )
            y, t = sol.y[:, -1], float(sol.t[-1])
            if not opened and sol.t_events[0].size:
                opened, state["k"] = True, cds
            elif sol.t_events[-1].size:
                land = (t, y.copy())
            else:
                break
        if land is not None:
            break
    assert land is not None
    assert landing.time == pytest.approx(land[0], abs=1e-5)
    assert landing.east == pytest.approx(land[1][1], abs=1e-5)


@pytest.mark.xfail(
    strict=True,
    reason="D6: a member leaving a horizontal rail (rail_elevation = 0 is allowed) is at pad "
    "height with no upward speed, so it is 'held' and frozen dead at the end of the rail",
)
def test_a_member_leaving_a_horizontal_rail_is_not_frozen_at_the_end_of_it() -> None:
    result = run_along_rail(
        _grid(3.0, 0.01),
        h0=100.0,
        mass=2.0,
        elevation=0.0,
        rail_length=1.0,
        thrust=lambda t: 40.0 if t < 2.0 else 0.0,
    )
    north_end = result.trajectory.position_site[0, -1, 0]
    assert result.landings[0] is not None or north_end > 1.5  # observed: held at 1.0, speed 0


@pytest.mark.xfail(
    strict=True,
    reason="D7: metrics.impact.impact() extrapolates the speed linearly, so a canopy that opened "
    "a few samples before touch-down gives an impact speed 15% off the true one",
)
def test_the_impact_metric_of_a_stopped_run_follows_a_canopy_opened_just_before_touchdown() -> None:
    result = _fly(_up(60.0), [_chute(2.0, "height", height=3.0)], t_end=100.0, dt=0.1)
    found = impact_metrics.impact(result.trajectory)
    assert result.landings[0] is not None
    assert found.speed[0] == pytest.approx(result.landings[0].speed, rel=0.05)  # observed: 15%


def test_the_impact_metric_of_a_stopped_run_is_close_to_the_landing_for_a_ballistic_fall() -> None:
    for dt in (0.01, 0.5):
        result = _fly(_up(80.0), [], t_end=100.0, dt=dt)
        found = impact_metrics.impact(result.trajectory)
        landing = result.landings[0]
        assert landing is not None
        assert found.time[0] == pytest.approx(landing.time, abs=2e-3)
        assert found.speed[0] == pytest.approx(landing.speed, rel=1e-3)
