"""Figures of what a scenario feeds the simulation, to check the inputs before trusting a flight.

    save_figure(plot_inputs_overview_dashboard(config), "inputs.png")  # a dict or a Scenario
    plot_input_drag(config)                                            # shows itself in a notebook

Every function takes the scenario config (or an `InputData`, to build the models once and to give
an `axial` table or other limits) and returns a new matplotlib `Figure` (needs the `plots`
extra). The panels ask the models the flight is built from (`input_panels.py`)."""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping, Sequence
from typing import TYPE_CHECKING, Any

from rocket_physics.config.scenario import Scenario
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.presentation import input_panels as panels
from rocket_physics.presentation.input_panels import InputData
from rocket_physics.presentation.plot_style import INK, new_figure, note

if TYPE_CHECKING:
    from matplotlib.axes import Axes
    from matplotlib.figure import Figure

Inputs = InputData | Mapping[str, Any] | Scenario
_Panel = Callable[["Axes", InputData], None]

_PANEL_WIDTH, _PANEL_HEIGHT = 5.4, 4.1


def plot_input_drag(inputs: Inputs) -> Figure:
    """`C_D0` against Mach and the drag along the wind `C_A cos(alpha) + C_N sin(alpha)` at a few
    angles of attack."""
    return _single(panels.drag, inputs)


def plot_input_normal_force(inputs: Inputs) -> Figure:
    """The normal-force slope `C_N_alpha` (small angle) against Mach."""
    return _single(panels.normal_force, inputs)


def plot_input_normal_force_alpha(inputs: Inputs) -> Figure:
    """The normal force `C_N(Ma, alpha)` against Mach at a few angles of attack."""
    return _single(panels.normal_force_alpha, inputs)


def plot_input_axial_multiplier(inputs: Inputs) -> Figure:
    """OpenRocket's axial multiplier `f(alpha)` of `C_A = f(alpha) C_D0`, 0 to 180 degrees."""
    return _single(panels.axial_multiplier, inputs)


def plot_input_centre_of_pressure(inputs: Inputs) -> Figure:
    """The centre of pressure against Mach (small angle and at a few angles of attack), with the CG
    at liftoff and at burnout."""
    return _single(panels.centre_of_pressure, inputs)


def plot_input_static_margin(inputs: Inputs) -> Figure:
    """The static margin in calibres against Mach, at liftoff and at burnout."""
    return _single(panels.static_margin, inputs)


def plot_input_mass(inputs: Inputs) -> Figure:
    """Mass against time over the burn."""
    return _single(panels.mass, inputs)


def plot_input_centre_of_mass(inputs: Inputs) -> Figure:
    """Centre-of-mass station against time over the burn."""
    return _single(panels.centre_of_mass, inputs)


def plot_input_inertia(inputs: Inputs) -> Figure:
    """Roll inertia, and pitch and yaw inertia, against time over the burn."""
    return _grid((panels.roll_inertia, panels.transverse_inertia), inputs, columns=2)


def plot_input_atmosphere(inputs: Inputs) -> Figure:
    """Temperature, pressure, density and speed of sound against altitude."""
    drawn = (panels.temperature, panels.pressure, panels.density, panels.speed_of_sound)
    return _grid(drawn, inputs, columns=2)


def plot_input_thrust(inputs: Inputs) -> Figure:
    """The thrust curve against time."""
    return _single(panels.thrust, inputs)


def plot_input_wind(inputs: Inputs) -> Figure:
    """Wind speed and the direction it blows from, against height above the pad."""
    return _grid((panels.wind_speed, panels.wind_direction), inputs, columns=2)


#   The dashboards, one per topic like the flight ones in `plots.py`. In a dashboard a panel whose
#   data the scenario does not have (a point mass has no centre of mass, an atmosphere may not
#   give a speed of sound) says so instead of failing the figure.


def plot_inputs_overview_dashboard(inputs: Inputs) -> Figure:
    """One panel of each topic: drag, static margin, mass, thrust, density and wind speed."""
    drawn = (
        panels.drag,
        panels.static_margin,
        panels.mass,
        panels.thrust,
        panels.density,
        panels.wind_speed,
    )
    return _dashboard("Inputs overview", drawn, inputs, columns=3)


def plot_inputs_aerodynamics_dashboard(inputs: Inputs) -> Figure:
    """Drag, normal-force slope, normal force at angle of attack, centre of pressure, static margin
    against Mach, and the axial multiplier against angle of attack."""
    drawn = (
        panels.drag,
        panels.normal_force,
        panels.normal_force_alpha,
        panels.centre_of_pressure,
        panels.static_margin,
        panels.axial_multiplier,
    )
    return _dashboard("Aerodynamics", drawn, inputs, columns=3)


def plot_inputs_mass_dashboard(inputs: Inputs) -> Figure:
    """Mass, centre of mass, roll inertia and pitch/yaw inertia over the burn."""
    drawn = (panels.mass, panels.centre_of_mass, panels.roll_inertia, panels.transverse_inertia)
    return _dashboard("Mass properties", drawn, inputs, columns=2)


def plot_inputs_propulsion_dashboard(inputs: Inputs) -> Figure:
    """Thrust, propellant flow and delivered impulse over the burn."""
    drawn = (panels.thrust, panels.mass_flow, panels.impulse)
    return _dashboard("Propulsion", drawn, inputs, columns=3)


def plot_inputs_environment_dashboard(inputs: Inputs) -> Figure:
    """Temperature, pressure, density, speed of sound, wind speed and wind direction."""
    drawn = (
        panels.temperature,
        panels.pressure,
        panels.density,
        panels.speed_of_sound,
        panels.wind_speed,
        panels.wind_direction,
    )
    return _dashboard("Environment", drawn, inputs, columns=3)


def _dashboard(name: str, drawn: Sequence[_Panel], inputs: Inputs, columns: int) -> Figure:
    return _grid(drawn, inputs, columns=columns, heading=name, forgiving=True)


def _data(inputs: Inputs) -> InputData:
    return inputs if isinstance(inputs, InputData) else InputData(inputs)


def _single(panel: _Panel, inputs: Inputs) -> Figure:
    figure = new_figure(8.0, 4.8)
    panel(figure.subplots(), _data(inputs))
    return figure


def _grid(
    drawn: Sequence[_Panel],
    inputs: Inputs,
    *,
    columns: int,
    heading: str | None = None,
    forgiving: bool = False,
) -> Figure:
    data = _data(inputs)
    columns = min(columns, len(drawn))
    rows = math.ceil(len(drawn) / columns)
    figure = new_figure(max(columns * _PANEL_WIDTH, 8.0), rows * _PANEL_HEIGHT)
    for i, panel in enumerate(drawn):
        ax = figure.add_subplot(rows, columns, i + 1)
        try:
            panel(ax, data)
        except (ConfigError, ModelError) as error:
            if not forgiving:
                raise
            _say(ax, str(error), panel)
    if heading is not None:
        figure.suptitle(heading, x=0.01, ha="left", color=INK)
    return figure


def _say(ax: Axes, message: str, panel: _Panel) -> None:
    """Replace whatever of a panel got drawn by the reason it cannot be shown."""
    for artist in (*ax.lines, *ax.texts):
        artist.remove()
    ax.set_title(panel.__name__.replace("_", " ").capitalize(), loc="left", fontsize=11, color=INK)
    note(ax, "\n".join(_wrap(message)))


def _wrap(message: str, width: int = 38) -> list[str]:
    lines: list[str] = []
    current = ""
    for word in message.split():
        if current and len(current) + len(word) + 1 > width:
            lines.append(current)
            current = word
        else:
            current = f"{current} {word}".strip()
    return [*lines, current]
