"""Figures of a flight and of a Monte Carlo study: single plots and dashboards by topic.

    flight = FlightInfo(api.run_simulation("flight", config))  # works the history out once
    save_figure(plot_overview_dashboard(flight), "overview.png")
    plot_mach(flight)                                          # shows itself in a notebook
    plot_monte_carlo_dashboard(api.run_monte_carlo(config, samples=200))

Every function returns a new matplotlib `Figure` (needs the `plots` extra). The single figures and
the dashboards draw the same panels (`flight_panels.py`, `monte_carlo_panels.py`)."""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from functools import partial
from typing import TYPE_CHECKING

from rocket_physics.errors import ConfigError
from rocket_physics.presentation import flight_panels as panels
from rocket_physics.presentation import monte_carlo_panels as mc_panels
from rocket_physics.presentation.flight_info import FlightInfo
from rocket_physics.presentation.flight_panels import FlightData
from rocket_physics.presentation.plot_style import INK, new_figure
from rocket_physics.presentation.sensitivity import metric_sensitivity
from rocket_physics.types.monte_carlo import MonteCarloResult
from rocket_physics.types.results import SimulationResult

if TYPE_CHECKING:
    from matplotlib.figure import Figure

Flight = SimulationResult | FlightInfo
# A panel with its data bound, but for the axes and whether to name the events.
_Panel = Callable[..., None]

_PANEL_WIDTH, _PANEL_HEIGHT = 5.4, 4.1


def plot_altitude(flight: Flight) -> Figure:
    """Height above the pad against time."""
    return _single(panels.altitude, flight)


def plot_speed(flight: Flight) -> Figure:
    """Ground speed and air speed against time."""
    return _single(panels.speed, flight)


def plot_mach(flight: Flight) -> Figure:
    return _single(panels.mach, flight)


def plot_acceleration(flight: Flight) -> Figure:
    """Size of the acceleration, up to apogee."""
    return _single(panels.acceleration, flight)


def plot_thrust_drag(flight: Flight) -> Figure:
    """Thrust and body drag, up to apogee."""
    return _single(panels.thrust_drag, flight)


def plot_ground_track(flight: Flight) -> Figure:
    return _single(panels.ground_track, flight)


def plot_side_profile(flight: Flight) -> Figure:
    """Height above the pad against the distance from it, the events marked."""
    return _single(panels.side_profile, flight)


def plot_drag_coefficient_mach(flight: Flight) -> Figure:
    """Drag coefficient against Mach number, up to apogee; powered and coasting flight as two
    curves if they differ."""
    return _single(panels.drag_coefficient_mach, flight)


def plot_overview_dashboard(flight: Flight) -> Figure:
    """Altitude, speed, Mach, acceleration, thrust and drag, ground track."""
    data = FlightData(flight)
    drawn = (
        panels.altitude,
        panels.speed,
        panels.mach,
        panels.acceleration,
        panels.thrust_drag,
        panels.ground_track,
    )
    bound = [partial(p, flight=data) for p in drawn]
    return _dashboard("Flight overview", data, bound, label_at=None)  # the altitude names them


def plot_position_dashboard(flight: Flight) -> Figure:
    """Altitude, North, East and downrange against time, the side profile and the ground
    track."""
    data = FlightData(flight)
    figure = new_figure(3 * _PANEL_WIDTH, 2 * _PANEL_HEIGHT)
    grid = figure.add_gridspec(2, 3)
    drawn = (
        panels.altitude,
        panels.north,
        panels.east,
        panels.downrange,
        panels.side_profile,
        panels.ground_track,
    )
    cells = (grid[row, column] for row in range(2) for column in range(3))
    for panel, cell in zip(drawn, cells, strict=True):
        panel(figure.add_subplot(cell), data)  # the altitude panel names the event lines
    _heading(figure, "Position", data)
    return figure


def plot_motion_dashboard(flight: Flight) -> Figure:
    """Speed, velocity components, Mach and acceleration."""
    data = FlightData(flight)
    drawn = (panels.speed, panels.velocity, panels.mach, panels.acceleration)
    return _dashboard("Motion", data, [partial(p, flight=data) for p in drawn], columns=2)


def plot_forces_dashboard(flight: Flight) -> Figure:
    """Thrust and drag, dynamic pressure and drag coefficient up to apogee, the drag coefficient
    against Mach number, the actuator force if there is one, and each parachute opening on its own
    scale."""
    data = FlightData(flight)
    drawn: list[_Panel] = [partial(panels.thrust_drag, flight=data)]
    quantities = [
        ("dynamic_pressure", "Dynamic pressure"),
        ("drag_coefficient", "Drag coefficient"),
    ]
    drawn += [
        partial(panels.ascent_quantity, flight=data, name=name, text=text)
        for name, text in quantities
    ]
    drawn.append(partial(panels.drag_coefficient_mach, flight=data))
    if (data.get("actuator_force")[data.ascent()] != 0).any():
        drawn.append(
            partial(
                panels.ascent_quantity, flight=data, name="actuator_force", text="Actuator force"
            )
        )
    # a panel of its own for each opening: the spike would flatten everything else
    drawn += [
        lambda ax, labels, canopy=canopy, time=time: panels.parachute_opening(
            ax, data, canopy, time
        )
        for canopy, time in data.openings()
    ]
    return _dashboard("Forces", data, drawn)


def plot_states_dashboard(flight: Flight) -> Figure:
    """Everything the other dashboards do not show, one panel per quantity: whatever the result
    holds (mass, axis angles, control channels, estimates, ...)."""
    data = FlightData(flight)
    drawn = [
        partial(panels.state, flight=data, quantity=quantity, names=names)
        for (quantity, _unit), names in panels.state_groups(data).items()
    ]
    return _dashboard("States", data, drawn)


def plot_landing_scatter(study: MonteCarloResult) -> Figure:
    """Landing points, the landing ellipse and the pad."""
    figure = new_figure(8.0, 6.0)
    mc_panels.landing_scatter(figure.subplots(), study)
    return figure


def plot_apogee_histogram(study: MonteCarloResult) -> Figure:
    figure = new_figure(8.0, 4.8)
    mc_panels.histogram(figure.subplots(), study, "apogee_agl", "Apogee")
    return figure


def plot_sensitivity(study: MonteCarloResult, metric: str = "apogee_agl") -> Figure:
    """Which dispersed inputs drive `metric` (see `metric_sensitivity`)."""
    drivers = metric_sensitivity(study, metric)
    figure = new_figure(9.0, max(3.5, 1.5 + 0.45 * len(drivers.inputs)))
    mc_panels.sensitivity(figure.subplots(), drivers)
    return figure


def plot_monte_carlo_dashboard(study: MonteCarloResult) -> Figure:
    """Landing scatter, and histograms of apogee, rail exit speed (is the launch stable), maximum
    speed and landing speed (is the recovery soft enough). Below them what drives the apogee, if
    the study allows the fit."""
    try:
        drivers = metric_sensitivity(study)
    except ConfigError:  # too few flights, or nothing to attribute
        drivers = None
    height = 2 * _PANEL_HEIGHT + 1
    extra = 0.0 if drivers is None else max(2.5, 1.2 + 0.35 * len(drivers.inputs))
    figure = new_figure(3 * _PANEL_WIDTH, height + extra)
    top, bottom = figure, None
    if drivers is not None:
        # a part of its own: the long input names must not squeeze the panels above
        parts = figure.subfigures(2, 1, height_ratios=(height, extra), squeeze=False)
        top, bottom = parts[0, 0], parts[1, 0]
    grid = top.add_gridspec(2, 3, height_ratios=(1.25, 1))
    mc_panels.landing_scatter(top.add_subplot(grid[0, :2]), study)
    for cell, metric, heading in (
        (grid[0, 2], "apogee_agl", "Apogee"),
        (grid[1, 0], "rail_exit_speed", "Rail exit speed"),
        (grid[1, 1], "max_speed", "Maximum speed"),
        (grid[1, 2], "landing_speed", "Landing speed"),
    ):
        mc_panels.histogram(top.add_subplot(cell), study, metric, heading)
    if drivers is not None and bottom is not None:
        mc_panels.sensitivity(bottom.subplots(), drivers)
    counts = f"{study.samples} samples, {len(study.failed)} failed, {study.not_landed} did not land"
    _heading(figure, f"Monte Carlo: {counts}")
    return figure


def _single(panel: _Panel, flight: Flight) -> Figure:
    figure = new_figure(8.0, 4.8)
    panel(figure.subplots(), FlightData(flight), labels=True)
    return figure


def _dashboard(
    name: str, data: FlightData, drawn: Sequence[_Panel], columns: int = 3, label_at: int | None = 0
) -> Figure:
    """The panels row by row; the panel `label_at`, if any, names the event lines."""
    columns = min(columns, max(len(drawn), 1))
    rows = math.ceil(len(drawn) / columns)
    figure = new_figure(max(columns * _PANEL_WIDTH, 8.0), rows * _PANEL_HEIGHT)
    for i, panel in enumerate(drawn):
        panel(figure.add_subplot(rows, columns, i + 1), labels=i == label_at)
    _heading(figure, name, data)
    return figure


def _heading(figure: Figure, text: str, data: FlightData | None = None) -> None:
    """The figure title; with the flight `data`, it says what the dashed lines are."""
    if data is not None and data.marks():
        text += "  (dashed lines: events)"
    figure.suptitle(text, x=0.01, ha="left", color=INK)
