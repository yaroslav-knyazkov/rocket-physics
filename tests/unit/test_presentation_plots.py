"""Figures of a flight and of a Monte Carlo study, checked by the data they plot."""

from __future__ import annotations

import copy
import subprocess
import sys
import tomllib
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

import rocket_physics.api as api
from rocket_physics.errors import ConfigError
from rocket_physics.presentation import (
    FlightInfo,
    flight_columns,
    metric_sensitivity,
    plot_acceleration,
    plot_altitude,
    plot_apogee_histogram,
    plot_drag_coefficient_mach,
    plot_forces_dashboard,
    plot_ground_track,
    plot_landing_scatter,
    plot_mach,
    plot_monte_carlo_dashboard,
    plot_motion_dashboard,
    plot_overview_dashboard,
    plot_position_dashboard,
    plot_sensitivity,
    plot_side_profile,
    plot_speed,
    plot_states_dashboard,
    plot_thrust_drag,
    save_figure,
)
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.monte_carlo import (
    FailedSample,
    LandingScatter,
    MonteCarloResult,
    Statistics,
)
from rocket_physics.types.results import Provenance, SimulationResult
from rocket_physics.types.state import State
from rocket_physics.types.trajectory import EventLog, Trajectory

pytest.importorskip("matplotlib")
from matplotlib.figure import Figure  # noqa: E402

DEMO = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"
FLIGHT_FIGURES = (
    plot_altitude,
    plot_speed,
    plot_mach,
    plot_acceleration,
    plot_thrust_drag,
    plot_ground_track,
    plot_side_profile,
    plot_drag_coefficient_mach,
)
DASHBOARDS = (
    plot_overview_dashboard,
    plot_position_dashboard,
    plot_motion_dashboard,
    plot_forces_dashboard,
    plot_states_dashboard,
)


def _config(parachutes: bool = True) -> dict:
    config = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    config["integration"]["max_step"] = 0.05
    config["environment"]["atmosphere"] = {"name": "isa", "params": {}}
    if parachutes:
        config["recovery"] = {
            "parachutes": [
                {"drag_coefficient": 1.5, "area": 0.06, "open_at": "apogee", "delay": 1.0},
                {"drag_coefficient": 2.2, "area": 0.5, "open_at": "height", "height": 30.0},
            ]
        }
    return config


@pytest.fixture(scope="module")
def flight() -> FlightInfo:
    return FlightInfo(api.run_simulation("flight", _config()))


@pytest.fixture(scope="module")
def columns(flight: FlightInfo) -> dict[str, np.ndarray]:
    return {name.split(" [")[0]: values for name, values in flight_columns(flight).items()}


def _panels(figure: Figure) -> dict[str, object]:
    return {ax.get_title(loc="left"): ax for ax in figure.axes}


def _line(ax, gid: str):
    (line,) = [line for line in ax.get_lines() if line.get_gid() == gid]
    return line


def _data(ax, gid: str) -> tuple[np.ndarray, np.ndarray]:
    line = _line(ax, gid)
    return np.asarray(line.get_xdata()), np.asarray(line.get_ydata())


def _event_times(ax) -> list[float]:
    return sorted(line.get_xdata()[0] for line in ax.get_lines() if line.get_gid() == "event")


def _texts(figure: Figure) -> str:
    return " | ".join(text.get_text() for ax in figure.axes for text in ax.texts)


def _apogee(flight: FlightInfo) -> float:
    return flight.event_time("apogee")


def _without_events(result: SimulationResult, *kinds: str) -> SimulationResult:
    events = tuple(e for e in result.events.events if e.kind not in kinds)
    landings = (None,) if "ground_impact" in kinds else result.landings
    return replace(result, events=EventLog(events), landings=landings)


# -- single figures ------------------------------------------------------------------------------


@pytest.mark.parametrize("plot", FLIGHT_FIGURES + DASHBOARDS)
def test_every_flight_plot_is_a_figure_with_labelled_axes(plot, flight: FlightInfo) -> None:
    figure = plot(flight)
    assert isinstance(figure, Figure)
    for ax in figure.axes:
        assert ax.get_xlabel().endswith("]"), ax.get_title(loc="left")
        assert ax.get_ylabel(), ax.get_title(loc="left")
    figure.draw_without_rendering()


def test_altitude_plots_the_exported_column_and_marks_the_events(
    flight: FlightInfo, columns: dict[str, np.ndarray]
) -> None:
    (ax,) = plot_altitude(flight).axes
    t, altitude = _data(ax, "altitude_agl")
    np.testing.assert_array_equal(t, columns["t"])
    np.testing.assert_array_equal(altitude, columns["altitude_agl"])
    assert ax.get_ylabel() == "altitude above pad [m]"
    assert ax.get_xlabel() == "time [s]"
    expected = sorted(
        e.time
        for e in flight.result.events.events
        if e.kind in ("burnout", "apogee", "parachute_open", "ground_impact")
    )
    assert _event_times(ax) == expected
    for word in ("burnout", "apogee", "chute 1", "chute 2", "landing"):
        assert word in _texts(ax.figure)


def test_speed_shows_ground_and_air_speed(flight: FlightInfo, columns) -> None:
    (ax,) = plot_speed(flight).axes
    for name in ("speed", "air_speed"):
        np.testing.assert_array_equal(_data(ax, name)[1], columns[name])
    assert ax.get_legend() is not None
    assert ax.get_ylabel().endswith("[m/s]")


def test_mach_plots_the_mach_column(flight: FlightInfo, columns) -> None:
    (ax,) = plot_mach(flight).axes
    np.testing.assert_array_equal(_data(ax, "mach")[1], columns["mach"])


def test_acceleration_and_forces_stop_at_apogee(flight: FlightInfo, columns) -> None:
    ascent = columns["t"] <= _apogee(flight)
    (ax,) = plot_acceleration(flight).axes
    np.testing.assert_array_equal(_data(ax, "acceleration")[1], columns["acceleration"][ascent])
    assert "apogee" in ax.get_title(loc="left")
    assert "$^2$" in ax.get_ylabel()
    (ax,) = plot_thrust_drag(flight).axes
    for name in ("thrust", "body_drag"):
        t, values = _data(ax, name)
        np.testing.assert_array_equal(t, columns["t"][ascent])
        np.testing.assert_array_equal(values, columns[name][ascent])
    assert [line for line in ax.get_lines() if line.get_gid() == "chute_drag"] == []
    assert max(_event_times(ax)) < _apogee(flight)


def test_the_ground_track_is_east_against_north_on_equal_axes(flight: FlightInfo, columns) -> None:
    (ax,) = plot_ground_track(flight).axes
    east, north = _data(ax, "track")
    np.testing.assert_array_equal(east, columns["x_E"])
    np.testing.assert_array_equal(north, columns["x_N"])
    assert ax.get_aspect() == 1.0
    assert (ax.get_xlabel(), ax.get_ylabel()) == ("East [m]", "North [m]")
    for word in ("pad", "apogee", "landing"):
        assert word in _texts(ax.figure)


# -- dashboards ----------------------------------------------------------------------------------


def test_the_overview_has_the_six_panels(flight: FlightInfo) -> None:
    assert list(_panels(plot_overview_dashboard(flight))) == [
        "Altitude",
        "Speed",
        "Mach number",
        "Acceleration, to apogee",
        "Thrust and drag, to apogee",
        "Ground track",
    ]


def test_a_dashboard_and_the_single_figure_plot_the_same_data(flight: FlightInfo) -> None:
    single = plot_mach(flight).axes[0]
    for dashboard in (plot_overview_dashboard, plot_motion_dashboard):
        panel = _panels(dashboard(flight))["Mach number"]
        np.testing.assert_array_equal(_data(panel, "mach"), _data(single, "mach"))


def test_the_position_dashboard(flight: FlightInfo, columns) -> None:
    panels = _panels(plot_position_dashboard(flight))
    assert list(panels) == [
        "Altitude",
        "North",
        "East",
        "Downrange distance",
        "Side profile",
        "Ground track",
    ]
    np.testing.assert_array_equal(_data(panels["North"], "x_N")[1], columns["x_N"])
    np.testing.assert_array_equal(_data(panels["East"], "x_E")[1], columns["x_E"])
    np.testing.assert_allclose(
        _data(panels["Downrange distance"], "downrange")[1],
        np.hypot(columns["x_N"], columns["x_E"]),
    )


def test_the_motion_dashboard(flight: FlightInfo, columns) -> None:
    panels = _panels(plot_motion_dashboard(flight))
    assert list(panels) == [
        "Speed",
        "Velocity components",
        "Mach number",
        "Acceleration, to apogee",
    ]
    for name in ("v_N", "v_E", "v_D"):
        np.testing.assert_array_equal(_data(panels["Velocity components"], name)[1], columns[name])


def test_the_forces_dashboard_zooms_on_each_parachute_opening(flight: FlightInfo, columns) -> None:
    panels = _panels(plot_forces_dashboard(flight))
    assert list(panels) == [
        "Thrust and drag, to apogee",
        "Dynamic pressure, to apogee",
        "Drag coefficient, to apogee",
        "Drag coefficient against Mach, to apogee",
        "Parachute 1 opening",
        "Parachute 2 opening",
    ]
    ascent = columns["t"] <= _apogee(flight)
    for title, name in (
        ("Dynamic pressure, to apogee", "dynamic_pressure"),
        ("Drag coefficient, to apogee", "drag_coefficient"),
    ):
        np.testing.assert_array_equal(_data(panels[title], name)[1], columns[name][ascent])
    opened = [e.time for e in flight.result.events.events if e.kind == "parachute_open"]
    for number, time in enumerate(opened, start=1):
        t, drag = _data(panels[f"Parachute {number} opening"], "chute_drag")
        assert t[0] < time < t[-1] and t[-1] - t[0] < 10.0
        window = (columns["t"] >= t[0]) & (columns["t"] <= t[-1])
        np.testing.assert_array_equal(drag, columns["chute_drag"][window])
        assert drag.max() > 0.0
        assert time in _event_times(panels[f"Parachute {number} opening"])


def test_no_parachute_no_parachute_panel() -> None:
    result = api.run_simulation("flight", _config(parachutes=False))
    assert list(_panels(plot_forces_dashboard(result))) == [
        "Thrust and drag, to apogee",
        "Dynamic pressure, to apogee",
        "Drag coefficient, to apogee",
        "Drag coefficient against Mach, to apogee",
    ]


# -- side profile and drag against Mach ----------------------------------------------------------


def test_the_side_profile_is_altitude_against_downrange(flight: FlightInfo, columns) -> None:
    (ax,) = plot_side_profile(flight).axes
    distance, altitude = _data(ax, "profile")
    np.testing.assert_allclose(distance, np.hypot(columns["x_N"], columns["x_E"]))
    np.testing.assert_array_equal(altitude, columns["altitude_agl"])
    assert ax.get_xlabel() == "distance from pad [m]"
    assert ax.get_ylabel() == "altitude above pad [m]"
    assert ax.get_aspect() == 1.0
    for word in ("pad", "burnout", "apogee", "chute 1", "chute 2", "landing"):
        assert word in _texts(ax.figure)
    apogee = _apogee(flight)
    marked = [line.get_xydata()[0] for line in ax.get_lines() if line.get_gid() == "mark"]
    at_apogee = (
        np.interp(apogee, columns["t"], distance),
        np.interp(apogee, columns["t"], altitude),
    )
    assert any(np.allclose(point, at_apogee) for point in marked)


def _with_history(flight: FlightInfo, **changes) -> FlightInfo:
    info = FlightInfo(flight.result)
    info.__dict__["history"] = replace(flight.history, **changes)
    return info


def test_one_drag_curve_when_powered_and_coasting_agree(flight: FlightInfo, columns) -> None:
    (ax,) = plot_drag_coefficient_mach(flight).axes
    ascent = columns["t"] <= _apogee(flight)
    mach, cd = _data(ax, "drag_coefficient")
    np.testing.assert_array_equal(mach, columns["mach"][ascent])
    np.testing.assert_array_equal(cd, columns["drag_coefficient"][ascent])
    assert ax.get_legend() is None
    assert (ax.get_xlabel(), ax.get_ylabel()) == ("Mach [-]", "drag coefficient [-]")


def test_powered_and_coasting_drag_are_told_apart(flight: FlightInfo, columns) -> None:
    mach, thrust = flight.history.mach, flight.history.thrust
    cd = np.where(thrust > 0, 0.4, 0.6) + 0.1 * mach
    (ax,) = plot_drag_coefficient_mach(_with_history(flight, drag_coefficient=cd)).axes
    ascent = columns["t"] <= _apogee(flight)
    for gid, keep in (("powered", ascent & (thrust > 0)), ("coasting", ascent & (thrust <= 0))):
        x, y = _data(ax, gid)
        np.testing.assert_array_equal(x, mach[keep])
        np.testing.assert_array_equal(y, cd[keep])
    legend = [text.get_text() for text in ax.get_legend().get_texts()]
    assert legend == ["motor burning", "coasting"]


def test_drag_against_mach_without_a_speed_of_sound_says_so(flight: FlightInfo) -> None:
    info = _with_history(flight, mach=np.full_like(flight.history.t, np.nan))
    figure = plot_drag_coefficient_mach(info)
    figure.draw_without_rendering()
    assert "no data" in _texts(figure)


def test_an_actuator_force_gets_a_panel(flight: FlightInfo) -> None:
    info = FlightInfo(flight.result)
    force = np.full_like(info.history.t, 3.0)
    info.__dict__["history"] = replace(flight.history, actuator_force=force)
    panel = _panels(plot_forces_dashboard(info))["Actuator force, to apogee"]
    assert set(_data(panel, "actuator_force")[1]) == {3.0}


# -- states --------------------------------------------------------------------------------------


def test_the_states_dashboard_holds_what_the_other_dashboards_do_not(flight: FlightInfo) -> None:
    titles = list(_panels(plot_states_dashboard(flight)))
    assert {"mass", "axis elevation", "axis azimuth"} <= set(titles)
    for shown in ("x N", "v", "speed", "mach", "thrust", "altitude agl", "altitude msl", "x D"):
        assert shown not in titles


def test_an_unknown_state_appears_on_the_states_dashboard(flight: FlightInfo) -> None:
    trajectory = flight.result.trajectory
    tank = np.linspace(0.0, 1.0, trajectory.t.size)[np.newaxis]
    aux = {**trajectory.aux, "tank_pressure": tank}
    result = replace(flight.result, trajectory=replace(trajectory, aux=aux))
    panel = _panels(plot_states_dashboard(result))["tank pressure"]
    np.testing.assert_array_equal(_data(panel, "tank_pressure")[1], tank[0])
    assert panel.get_ylabel()


def _raw(frame: bool = True) -> SimulationResult:
    """A result without a scenario, with states and estimates nobody knows."""
    layout = State(
        kind="6dof",
        fields=(("pos", 3), ("vel", 3), ("quat", 4), ("omega", 3), ("mass", 1)),
        n_state=14,
    )
    t = np.linspace(0.0, 1.0, 5)
    y = np.arange(70, dtype=float).reshape(1, 5, 14) / 7.0
    trajectory = Trajectory(
        t=t,
        y=y,
        layout=layout,
        frame=LaunchFrame(earth="flat", latitude=45.0, elevation=100.0) if frame else None,
    )
    trajectory.aux["estimate_cov"] = np.arange(20, dtype=float).reshape(1, 5, 2, 2)
    provenance = Provenance("0", "unknown", 2, 0, {}, "rk4", 0.25)
    return SimulationResult(trajectory, EventLog(), {}, {}, provenance)


def test_components_of_one_quantity_share_a_panel() -> None:
    result = _raw()
    panels = _panels(plot_states_dashboard(result))
    assert list(panels) == ["q", "omega", "mass", "estimate cov"]
    assert panels["q"].get_ylabel().endswith("[-]")
    assert panels["omega"].get_ylabel().endswith("[rad/s]")
    for i in range(4):
        np.testing.assert_array_equal(
            _data(panels["q"], f"q_{i}")[1], result.trajectory.y[0, :, 6 + i]
        )
    for name in ("0_0", "0_1", "1_0", "1_1"):
        _line(panels["estimate cov"], f"estimate_cov_{name}")


def test_a_raw_result_has_position_plots_but_says_what_the_others_need() -> None:
    result = _raw()
    plot_ground_track(result)
    for plot in (plot_altitude, plot_mach, plot_thrust_drag, plot_overview_dashboard):
        with pytest.raises(ConfigError, match="api.run_simulation"):
            plot(result)
    with pytest.raises(ConfigError, match="x_E"):
        plot_ground_track(_raw(frame=False))


# -- incomplete flights --------------------------------------------------------------------------


@pytest.mark.parametrize("plot", FLIGHT_FIGURES + DASHBOARDS)
def test_a_flight_without_apogee_or_landing_is_plotted_whole(plot, flight: FlightInfo) -> None:
    result = _without_events(flight.result, "apogee", "ground_impact")
    figure = plot(result)
    figure.draw_without_rendering()
    assert "landing" not in _texts(figure)
    assert not any("apogee" in ax.get_title(loc="left") for ax in figure.axes)


def test_the_track_of_a_flight_that_never_lands_ends_at_the_run_end(flight: FlightInfo) -> None:
    figure = plot_ground_track(_without_events(flight.result, "ground_impact"))
    assert "end of run" in _texts(figure)
    assert "landing" not in _texts(figure)


def test_a_mach_number_that_is_all_nan_is_said_so(flight: FlightInfo) -> None:
    info = FlightInfo(flight.result)
    info.__dict__["history"] = replace(flight.history, mach=np.full_like(flight.history.t, np.nan))
    figure = plot_mach(info)
    figure.draw_without_rendering()
    assert "no data" in _texts(figure)


# -- Monte Carlo ---------------------------------------------------------------------------------


def _study(samples: int = 20, landed: int = 16, failed: int = 2) -> MonteCarloResult:
    rng = np.random.default_rng(1)
    metrics = {
        name: rng.uniform(10.0, 20.0, samples)
        for name in (
            "apogee_agl",
            "max_speed",
            "rail_exit_speed",
            "landing_north",
            "landing_east",
            "landing_range",
            "landing_speed",
        )
    }
    bad = tuple(FailedSample(k, "boom") for k in range(failed))
    for name, values in metrics.items():
        values[:failed] = np.nan
        if name.startswith("landing"):
            values[failed + landed :] = np.nan
    count = min(landed, samples - failed)
    statistics = {
        name: Statistics(int(np.isfinite(v).sum()), *[np.nan] * 8) for name, v in metrics.items()
    }
    ellipse = LandingScatter(count, 15.0, 14.0, 3.0, 2.0, 30.0) if count else None
    return MonteCarloResult(samples, 1, {}, {}, metrics, bad, statistics, ellipse)


def test_the_landing_scatter_shows_points_ellipses_and_pad() -> None:
    study = _study()
    (ax,) = plot_landing_scatter(study).axes
    east, north = _data(ax, "samples")
    finite = np.isfinite(study.metrics["landing_east"])
    np.testing.assert_array_equal(east, study.metrics["landing_east"][finite])
    np.testing.assert_array_equal(north, study.metrics["landing_north"][finite])
    np.testing.assert_array_equal(_data(ax, "pad"), ([0.0], [0.0]))
    one_sigma, ninety_five = ax.patches
    assert one_sigma.center == (14.0, 15.0)
    assert (one_sigma.width, one_sigma.height, one_sigma.angle) == (6.0, 4.0, 60.0)
    assert ninety_five.width == pytest.approx(6.0 * 2.4477, rel=1e-4)
    assert ax.get_aspect() == 1.0
    assert "16 of 20" in ax.get_title(loc="left")


def test_the_apogee_histogram_counts_the_flights_that_flew() -> None:
    study = _study()
    (ax,) = plot_apogee_histogram(study).axes
    assert sum(patch.get_height() for patch in ax.patches) == 18
    assert ax.get_xlabel().endswith("[m]")
    median = np.nanmedian(study.metrics["apogee_agl"])
    assert _line(ax, "median").get_xdata()[0] == median


def test_the_monte_carlo_dashboard() -> None:
    figure = plot_monte_carlo_dashboard(_study())
    titles = list(_panels(figure))
    assert len(titles) == 5
    assert titles[1:] == ["Apogee", "Rail exit speed", "Maximum speed", "Landing speed"]
    for ax in figure.axes:
        assert ax.get_xlabel().endswith("]")
    assert "2 failed" in figure.get_suptitle()
    figure.draw_without_rendering()


@pytest.mark.parametrize("failed", [0, 20])
def test_a_study_where_nothing_landed(failed: int) -> None:
    study = _study(landed=0, failed=failed)
    figure = plot_monte_carlo_dashboard(study)
    figure.draw_without_rendering()
    assert "no sample landed" in _texts(figure)
    assert not figure.axes[0].patches


def _sensitive_study(samples: int = 20) -> MonteCarloResult:
    rng = np.random.default_rng(3)
    inputs = {
        "rocket.dry_mass": rng.normal(8.0, 0.1, samples),
        "recovery.parachutes.0.drag_coefficient": rng.normal(1.0, 0.1, samples),
        "motor.thrust_curve.F": rng.normal(1.0, 0.03, samples),
    }
    study = _study(samples, landed=samples, failed=0)
    study.metrics["apogee_agl"] = (
        2000.0
        - 100.0 * inputs["rocket.dry_mass"]
        + 1000.0 * inputs["motor.thrust_curve.F"]
        + rng.normal(0.0, 1.0, samples)
    )
    return replace(study, inputs=inputs)


def test_the_sensitivity_chart_shows_signed_effects_largest_on_top() -> None:
    study = _sensitive_study()
    expected = metric_sensitivity(study)
    (ax,) = plot_sensitivity(study).axes
    bars = ax.patches
    np.testing.assert_allclose([bar.get_width() for bar in bars], expected.effect)
    assert [label.get_text() for label in ax.get_yticklabels()] == list(expected.inputs)
    assert ax.yaxis_inverted()  # the first, largest, is drawn at the top
    assert bars[0].get_width() > 0 > bars[1].get_width()
    for share in expected.share:
        assert f"{share:.1f} %" in _texts(ax.figure)
    title = ax.get_title(loc="left")
    assert f"linear approximation error {expected.lae:.1f} %" in title
    assert ax.get_xlabel().endswith("[m]")
    ax.figure.draw_without_rendering()


def test_the_monte_carlo_dashboard_gets_a_sensitivity_panel() -> None:
    figure = plot_monte_carlo_dashboard(_sensitive_study())
    assert len(figure.axes) == 6
    assert figure.axes[-1].get_title(loc="left").startswith("Apogee above the pad: sensitivity")
    figure.draw_without_rendering()


def test_a_study_too_small_for_the_fit_has_its_dashboard_without_the_panel() -> None:
    study = _sensitive_study(samples=3)
    assert len(plot_monte_carlo_dashboard(study).axes) == 5
    with pytest.raises(ConfigError, match="at least 5"):
        plot_sensitivity(study)


# -- saving and the optional extra ---------------------------------------------------------------


def test_save_figure_writes_the_file_and_leaves_pyplot_alone(
    flight: FlightInfo, tmp_path: Path
) -> None:
    before = copy.copy(sys.modules.get("matplotlib.pyplot"))
    path = save_figure(plot_altitude(flight), tmp_path / "new" / "altitude.png")
    assert path.read_bytes().startswith(b"\x89PNG")
    assert sys.modules.get("matplotlib.pyplot") is before


def test_a_figure_displays_itself_in_a_notebook(flight: FlightInfo) -> None:
    assert plot_altitude(flight)._repr_png_().startswith(b"\x89PNG")


def _run(code: str) -> None:
    subprocess.run([sys.executable, "-c", code], check=True, capture_output=True, text=True)


def test_presentation_imports_without_loading_matplotlib() -> None:
    _run(
        "import sys, rocket_physics.presentation\n"
        "assert not any(name.split('.')[0] == 'matplotlib' for name in sys.modules)\n"
    )


def test_without_matplotlib_csv_works_and_a_plot_names_the_extra(tmp_path: Path) -> None:
    _run(
        "import sys\n"
        "sys.modules['matplotlib'] = None\n"
        "from tomllib import loads\n"
        "from pathlib import Path\n"
        "import rocket_physics.api as api\n"
        "from rocket_physics import presentation as p\n"
        f"config = loads(Path({str(DEMO)!r}).read_text(encoding='utf-8'))\n"
        "result = api.run_simulation('flight', config)\n"
        f"p.write_flight_csv(result, {str(tmp_path / 'f.csv')!r})\n"
        "try:\n"
        "    p.plot_altitude(result)\n"
        "except ImportError as error:\n"
        "    assert 'plots' in str(error), error\n"
        "else:\n"
        "    raise AssertionError('no error')\n"
    )
