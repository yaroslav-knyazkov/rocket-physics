"""The panels of a flight, each drawn onto an `Axes`; `plots.py` arranges them into figures.

The data is that of `flight_columns`, looked up by the name without the unit. A data line has the
column name as its `gid`, an event line has `gid="event"`."""

from __future__ import annotations

import math
import re
from collections.abc import Sequence
from typing import TYPE_CHECKING

import numpy as np

from rocket_physics.errors import ConfigError
from rocket_physics.presentation.csv_export import flight_columns
from rocket_physics.presentation.flight_info import FlightInfo
from rocket_physics.presentation.plot_style import INK, MUTED, note, style, title
from rocket_physics.types.results import SimulationResult

if TYPE_CHECKING:
    from matplotlib.axes import Axes

#: Columns the other dashboards show; `x_D` and `altitude_msl` are the altitude again.
SHOWN_ELSEWHERE = frozenset(
    "t x_N x_E x_D altitude_agl altitude_msl speed air_speed v_N v_E v_D mach acceleration "
    "thrust body_drag chute_drag actuator_force dynamic_pressure drag_coefficient".split()
)
_MARKED = {"burnout": "burnout", "apogee": "apogee", "airbrake_open": "airbrake"}
# Event names closer than this share of the time axis are written as one.
_MERGE_SHARE = 0.04
# Seconds shown before and after a canopy opens.
_OPENING_WINDOW = (1.0, 4.0)
# Drag coefficients closer than this share are one curve.
_SAME_CD_RTOL = 0.01


class FlightData:
    """The columns and events of a one-member flight."""

    def __init__(self, flight: SimulationResult | FlightInfo) -> None:
        result = flight.result if isinstance(flight, FlightInfo) else flight
        self.columns: dict[str, np.ndarray] = {}
        self.units: dict[str, str] = {}
        for header, values in flight_columns(flight).items():
            name, _, unit = header.partition(" [")
            self.columns[name] = values
            self.units[name] = unit.removesuffix("]")
        self.t = self.columns["t"]
        self.events = result.events.events

    def get(self, name: str) -> np.ndarray:
        if name not in self.columns:
            raise ConfigError(
                f"this flight has no {name!r} column; it needs a result with its scenario and "
                "launch frame, from api.run_simulation('flight', config)"
            )
        return self.columns[name]

    def label(self, name: str, text: str) -> str:
        """An axis label: `text [unit of the column]`."""
        unit = self.units.get(name) or "-"
        return f"{text} [{unit.replace('^2', '$^2$')}]"

    def time_of(self, kind: str) -> float | None:
        return next((e.time for e in self.events if e.kind == kind), None)

    def openings(self) -> list[tuple[int, float]]:
        """`(canopy number, time)` of every parachute that opened."""
        return [(e.canopy or 1, e.time) for e in self.events if e.kind == "parachute_open"]

    def ascent(self) -> np.ndarray:
        """The samples up to apogee; all of them if the flight has none."""
        apogee = self.time_of("apogee")
        return np.ones(self.t.shape, dtype=bool) if apogee is None else self.t <= apogee

    def to_apogee(self, text: str) -> str:
        return text if self.time_of("apogee") is None else f"{text}, to apogee"

    def marks(self) -> list[tuple[float, str]]:
        """`(time, name)` of the events worth marking, in time order."""
        canopies = len(self.openings())
        marks = []
        for event in self.events:
            if event.kind == "parachute_open":
                text = "chute" if canopies == 1 else f"chute {event.canopy or 1}"
            elif event.kind == "ground_impact":
                text = "landing"
            elif event.kind in _MARKED:
                text = _MARKED[event.kind]
            else:
                continue
            marks.append((event.time, text))
        return sorted(marks)


def _grouped(marks: list[tuple[float, str]], span: float) -> list[tuple[float, str]]:
    groups: list[tuple[float, str]] = []
    last = -math.inf
    for time, text in marks:
        if time - last < _MERGE_SHARE * span:
            groups[-1] = (groups[-1][0], f"{groups[-1][1]} + {text}")
        else:
            groups.append((time, text))
        last = time
    return groups


def _events(ax: Axes, flight: FlightData, t: np.ndarray, labels: bool) -> None:
    """A dashed line at every event inside the times `t`, named above the panel if `labels`."""
    if t.size == 0:
        return
    start, end = float(t[0]), float(t[-1])
    marks = [(time, text) for time, text in flight.marks() if start <= time <= end]
    for time, _ in marks:
        ax.axvline(time, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)), zorder=1, gid="event")
    if not labels:
        return
    for time, text in _grouped(marks, end - start):
        ax.annotate(
            text,
            (time, 1.0),
            xycoords=("data", "axes fraction"),
            xytext=(0, 3),
            textcoords="offset points",
            fontsize=8,
            color=MUTED,
            ha="right" if time - start > 0.85 * (end - start) else "left",
        )


def _time_panel(
    ax: Axes,
    flight: FlightData,
    heading: str,
    ylabel: str,
    lines: Sequence[tuple[str, str]],
    keep: np.ndarray | slice = slice(None),
    labels: bool = False,
    values: dict[str, np.ndarray] | None = None,
) -> None:
    """`lines` is `(column, legend entry)`; `values` overrides the columns of the flight."""
    style(ax)
    t = flight.t[keep]
    finite = np.zeros(t.shape, dtype=bool)
    for column, text in lines:
        y = (values[column] if values else flight.get(column))[keep]
        finite |= np.isfinite(y)
        ax.plot(t, y, linewidth=2, label=text, gid=column)
    if finite.any():
        _events(ax, flight, t[finite], labels)
    else:
        note(ax, "no data")
    if 1 < len(lines) <= 24:
        ax.legend(
            frameon=False,
            fontsize=8 if len(lines) > 4 else 9,
            ncols=math.ceil(len(lines) / 8),
        )
    title(ax, heading, pad=18 if labels else None)
    ax.set_xlabel("time [s]")
    ax.set_ylabel(ylabel)


def altitude(ax: Axes, flight: FlightData, labels: bool = False) -> None:
    """Height above the pad, the events named on the curve (always, so `labels` is not used)."""
    height = flight.get("altitude_agl")
    _time_panel(
        ax,
        flight,
        "Altitude",
        flight.label("altitude_agl", "altitude above pad"),
        [("altitude_agl", "altitude")],
    )
    span = float(flight.t[-1] - flight.t[0])
    for time, text in _grouped(flight.marks(), span):
        y = float(np.interp(time, flight.t, height))
        late = time - flight.t[0] > 0.85 * span
        ax.plot(time, y, "o", color=INK, markersize=5)
        ax.annotate(
            text,
            (time, y),
            xytext=(-5 if late else 5, 4),
            textcoords="offset points",
            fontsize=8,
            ha="right" if late else "left",
        )
    ax.margins(y=0.1)


def speed(ax: Axes, flight: FlightData, labels: bool = False) -> None:
    _time_panel(
        ax,
        flight,
        "Speed",
        flight.label("speed", "speed"),
        [("speed", "ground"), ("air_speed", "air")],
        labels=labels,
    )


def velocity(ax: Axes, flight: FlightData, labels: bool = False) -> None:
    _time_panel(
        ax,
        flight,
        "Velocity components",
        flight.label("v_N", "velocity"),
        [("v_N", "North"), ("v_E", "East"), ("v_D", "Down")],
        labels=labels,
    )


def mach(ax: Axes, flight: FlightData, labels: bool = False) -> None:
    _time_panel(ax, flight, "Mach number", "Mach [-]", [("mach", "Mach")], labels=labels)


def acceleration(ax: Axes, flight: FlightData, labels: bool = False) -> None:
    _time_panel(
        ax,
        flight,
        flight.to_apogee("Acceleration"),
        flight.label("acceleration", "acceleration"),
        [("acceleration", "acceleration")],
        keep=flight.ascent(),
        labels=labels,
    )


def thrust_drag(ax: Axes, flight: FlightData, labels: bool = False) -> None:
    _time_panel(
        ax,
        flight,
        flight.to_apogee("Thrust and drag"),
        flight.label("thrust", "force"),
        [("thrust", "thrust"), ("body_drag", "body drag")],
        keep=flight.ascent(),
        labels=labels,
    )


def ascent_quantity(ax: Axes, flight: FlightData, name: str, text: str, labels: bool) -> None:
    """One column up to apogee, such as the dynamic pressure."""
    _time_panel(
        ax,
        flight,
        flight.to_apogee(text),
        flight.label(name, text.lower()),
        [(name, text)],
        keep=flight.ascent(),
        labels=labels,
    )


def parachute_opening(ax: Axes, flight: FlightData, canopy: int, time: float) -> None:
    before, after = _OPENING_WINDOW
    _time_panel(
        ax,
        flight,
        f"Parachute {canopy} opening",
        flight.label("chute_drag", "parachute drag"),
        [("chute_drag", "parachute drag")],
        keep=(flight.t >= time - before) & (flight.t <= time + after),
        labels=True,
    )


def north(ax: Axes, flight: FlightData, labels: bool = False) -> None:
    ylabel = flight.label("x_N", "North of pad")
    _time_panel(ax, flight, "North", ylabel, [("x_N", "North")], labels=labels)


def east(ax: Axes, flight: FlightData, labels: bool = False) -> None:
    ylabel = flight.label("x_E", "East of pad")
    _time_panel(ax, flight, "East", ylabel, [("x_E", "East")], labels=labels)


def downrange(ax: Axes, flight: FlightData, labels: bool = False) -> None:
    distance = np.hypot(flight.get("x_N"), flight.get("x_E"))
    _time_panel(
        ax,
        flight,
        "Downrange distance",
        flight.label("x_N", "distance from pad"),
        [("downrange", "downrange")],
        labels=labels,
        values={"downrange": distance},
    )


def ground_track(ax: Axes, flight: FlightData, labels: bool = False) -> None:
    """East against North with equal scales; the pad, apogee and end are named (`labels` is not
    used: there is no time axis)."""
    x, y = flight.get("x_E"), flight.get("x_N")
    style(ax)
    ax.plot(x, y, linewidth=2, gid="track")
    marks = [] if (apogee := flight.time_of("apogee")) is None else [(apogee, "apogee")]
    _path_points(ax, flight, x, y, marks)
    ax.set_xlabel(flight.label("x_E", "East"))
    ax.set_ylabel(flight.label("x_N", "North"))
    title(ax, "Ground track")


def side_profile(ax: Axes, flight: FlightData, labels: bool = False) -> None:
    """Height above the pad against the distance from it, with equal scales; the events are
    named on the path (`labels` is not used: there is no time axis)."""
    distance = np.hypot(flight.get("x_N"), flight.get("x_E"))
    height = flight.get("altitude_agl")
    style(ax)
    ax.plot(distance, height, linewidth=2, gid="profile")
    marks = [(time, text) for time, text in flight.marks() if text != "landing"]  # it is the end
    _path_points(ax, flight, distance, height, marks)
    ax.set_xlabel(flight.label("x_N", "distance from pad"))
    ax.set_ylabel(flight.label("altitude_agl", "altitude above pad"))
    title(ax, "Side profile")


def _path_points(
    ax: Axes, flight: FlightData, x: np.ndarray, y: np.ndarray, marks: list[tuple[float, str]]
) -> None:
    """Dots on the path `(x, y)` at the pad, at the `(time, name)` `marks` and at its end, with
    equal scales; the names of dots that nearly coincide are written as one."""
    points = [(float(x[0]), float(y[0]), "pad")]
    for time, text in marks:
        points.append(
            (float(np.interp(time, flight.t, x)), float(np.interp(time, flight.t, y)), text)
        )
    end = "end of run" if flight.time_of("ground_impact") is None else "landing"
    points.append((float(x[-1]), float(y[-1]), end))

    near = 0.06 * max(float(np.ptp(x)), float(np.ptp(y)), 1.0)
    named: list[tuple[float, float, str]] = []
    for px, py, text in points:
        for i, (qx, qy, other) in enumerate(named):
            if math.hypot(px - qx, py - qy) < near:
                named[i] = (qx, qy, f"{other} + {text}")
                break
        else:
            named.append((px, py, text))
        ax.plot(px, py, "o", color=INK, markersize=6, markeredgecolor="white", gid="mark")
    for px, py, text in named:
        ax.annotate(
            text, (px, py), xytext=(0, 8), textcoords="offset points", fontsize=8, ha="center"
        )
    ax.set_aspect("equal", adjustable="datalim")
    ax.margins(0.1, 0.2)


def drag_coefficient_mach(ax: Axes, flight: FlightData, labels: bool = False) -> None:
    """The drag coefficient against Mach number up to apogee, as one curve unless it differs
    between the motor burning and coasting (`labels` is not used: there is no time axis)."""
    keep = flight.ascent()
    mach, cd = flight.get("mach")[keep], flight.get("drag_coefficient")[keep]
    powered = flight.get("thrust")[keep] > 0
    style(ax)
    if _phases_differ(mach, cd, powered):
        for part, gid, text in (
            (powered, "powered", "motor burning"),
            (~powered, "coasting", "coasting"),
        ):
            ax.plot(mach[part], cd[part], linewidth=2, label=text, gid=gid)
        ax.legend(frameon=False, fontsize=9)
    else:
        ax.plot(mach, cd, linewidth=2, gid="drag_coefficient")
    if not (np.isfinite(mach) & np.isfinite(cd)).any():
        note(ax, "no data")
    ax.set_xlabel("Mach [-]")
    ax.set_ylabel(flight.label("drag_coefficient", "drag coefficient"))
    title(ax, flight.to_apogee("Drag coefficient against Mach"))


def _phases_differ(mach: np.ndarray, cd: np.ndarray, powered: np.ndarray) -> bool:
    """Whether coasting has another drag coefficient than powered flight at the same Mach number,
    over the Mach numbers both pass."""
    finite = np.isfinite(mach) & np.isfinite(cd)
    burning, coasting = finite & powered, finite & ~powered
    if not coasting.any():
        return False
    order = np.argsort(mach[coasting])
    coast_mach, coast_cd = mach[coasting][order], cd[coasting][order]
    both = burning & (mach >= coast_mach[0]) & (mach <= coast_mach[-1])
    gap = np.abs(np.interp(mach[both], coast_mach, coast_cd) - cd[both])
    return bool((gap > _SAME_CD_RTOL * np.abs(cd[both])).any())


def state_groups(flight: FlightData) -> dict[tuple[str, str], list[str]]:
    """`(quantity, unit) -> columns` of everything no other dashboard shows; `q_0 ... q_3`,
    `omega_x ...` and matrix entries `name_i_j` are components of one quantity."""
    groups: dict[tuple[str, str], list[str]] = {}
    for name in flight.columns:
        if name in SHOWN_ELSEWHERE:
            continue
        quantity = re.sub(r"(?<=.)(_(\d+|[xyzNED]))+$", "", name)
        groups.setdefault((quantity, flight.units[name]), []).append(name)
    return groups


def state(
    ax: Axes, flight: FlightData, quantity: str, names: list[str], labels: bool = False
) -> None:
    text = quantity.replace("_", " ")
    _time_panel(
        ax,
        flight,
        text if len(names) <= 24 else f"{text} ({len(names)} components)",
        flight.label(names[0], text) if flight.units[names[0]] else text,
        [(name, name) for name in names],
        labels=labels,
    )
