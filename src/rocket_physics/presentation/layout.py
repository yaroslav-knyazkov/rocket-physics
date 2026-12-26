"""`presentation/layout.py` -- the one place that says what the console output of a flight or of a
Monte Carlo study contains and how it looks.

A section is a title, rows (`label`, `unit`, how to get the value, how to format it) and
optionally a table. To change what is printed, edit the entries below; `render.py` only draws
them, and the data a section returns (`data_<name>()`) comes from the same entries, so the two
cannot differ.

`get` takes the info object (`FlightInfo` or `MonteCarloInfo`): a row's value is `get(info)`; a
table cell is `get(info, item)` where `item` is whatever the table's `lines` function hands out
for that line (a time for the flight tables, a metric name for the Monte Carlo ones). All values
are SI and unrounded; `fmt` is only for printing. A value that is `None` or NaN prints as `n/a`.
The text is plain ASCII, so it prints on any console.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, NamedTuple

import numpy as np

from rocket_physics.config.dispersion import DISTRIBUTIONS
from rocket_physics.constants import STANDARD_GRAVITY_M_S2
from rocket_physics.metrics.dispersion import MIN_LANDINGS_FOR_ELLIPSE
from rocket_physics.types.trajectory import Event

# A 2D Gaussian scatter holds 95 % inside this many standard deviations: sqrt(-2 ln 0.05).
ELLIPSE_95_SCALE = 2.4477

# A landing closer to the pad than this has no bearing.
NO_DIRECTION_M = 1e-6


@dataclass(frozen=True)
class Row:
    key: str  # the name in the data dict
    label: str
    unit: str
    get: Callable[[Any], Any]
    fmt: str = ".1f"


@dataclass(frozen=True)
class Column:
    key: str
    label: str
    unit: str
    get: Callable[[Any, Any], Any]
    fmt: str = ".1f"
    per_line: bool = False  # a line's own `fmt` replaces this column's


class Line(NamedTuple):
    """One line of a table: its `label`, the `item` the columns read, and a `fmt` for the
    columns marked `per_line` (for a table whose lines have different units)."""

    label: str
    item: Any
    fmt: str | None = None


@dataclass(frozen=True)
class Table:
    columns: tuple[Column, ...]
    lines: Callable[[Any], list[Line]]


@dataclass(frozen=True)
class Section:
    name: str
    title: str
    rows: tuple[Row, ...] = ()
    table: Table | None = None


# -- helpers: how some of the values are obtained -------------------------------------------------


def _g(value: float) -> float:
    return value / STANDARD_GRAVITY_M_S2


def _landing(f: Any, field: str) -> float | None:
    return None if f.landing is None else getattr(f.landing, field)


def _bearing_deg(f: Any) -> float | None:
    """None when there is no landing, or it is on the pad (no direction)."""
    if f.landing is None or f.landing.ground_range < NO_DIRECTION_M:
        return None
    return float(np.degrees(np.arctan2(f.landing.east, f.landing.north)) % 360.0)


def _total_impulse(f: Any) -> float | None:
    curve = f.scenario.motor.thrust_curve
    if curve.t is None or curve.F is None:
        return None
    return float(np.trapezoid(curve.F, curve.t))


def _specific_impulse(f: Any) -> float | None:
    impulse = _total_impulse(f)
    if impulse is None:
        return None
    return impulse / (f.scenario.motor.propellant_mass * STANDARD_GRAVITY_M_S2)


def _max_time(f: Any, values: np.ndarray) -> float | None:
    """When `values` peaks; None when it never has a value (a Mach number without a speed of
    sound)."""
    return float(f.history.t[np.nanargmax(values)]) if np.isfinite(values).any() else None


def _peak(values: np.ndarray) -> float | None:
    return float(np.nanmax(values)) if np.isfinite(values).any() else None


def _interpolate(f: Any, time: float, t: np.ndarray, values: np.ndarray) -> float:
    """`values` (given at the samples `t`) at `time`. After touch-down the rocket rests, so the
    samples from there on are left out and the last step is extended along its own slope."""
    if f.landing is not None:
        flying = t <= f.landing.time
        t, values = t[flying], values[flying]
    value = float(np.interp(time, t, values))
    if time > t[-1] and t.size > 1:
        value = float(values[-1] + (values[-1] - values[-2]) / (t[-1] - t[-2]) * (time - t[-1]))
    return value


def _at_time(f: Any, time: float, name: str) -> float:
    """The history `name` at `time`."""
    return _interpolate(f, time, f.history.t, getattr(f.history, name))


def _gravity_models(f: Any) -> str:
    chosen = f.result.provenance.model_selection
    return f"{chosen['gravity_magnitude']}, {chosen['gravity_direction']}"


def _max_acceleration(f: Any) -> float | None:
    """The largest acceleration (g) before the first canopy opens. A canopy opens in an instant in
    this model, so the acceleration there is a jump whose size depends on the time step, not a
    number of the flight. The sample just before the opening is left out too: its slope is taken
    from the sample after."""
    history = f.history
    opened = [e.time for e in f.result.events.events if e.kind == "parachute_open"]
    if opened:
        next_t = np.append(history.t[1:], np.inf)
        before = history.acceleration[next_t < min(opened)]
    else:
        before = history.acceleration
    return _g(float(np.max(before))) if before.size else None


def _chute_drag_at_landing(f: Any) -> float | None:
    """The drag of the canopies at touch-down: the steady descent, about the weight."""
    return None if f.landing is None else _at_time(f, f.landing.time, "chute_drag")


def _event_label(event: Event) -> str:
    label = event.kind.replace("_", " ")
    if event.canopy is None:
        return label
    return label.replace("parachute", f"parachute {event.canopy}")  # "parachute 2 open"


def _event_lines(f: Any) -> list[Line]:
    return [Line(_event_label(e), e.time) for e in f.result.events.events]


def _aero_lines(f: Any) -> list[Line]:
    """The events, and the instants of the largest Mach number and dynamic pressure."""
    lines = _event_lines(f)
    for label, name in (("max Mach", "mach"), ("max dynamic pressure", "dynamic_pressure")):
        peak = _max_time(f, getattr(f.history, name))
        if peak is not None:
            lines.append(Line(label, peak))
    return sorted(lines, key=lambda line: line.item)


def _trajectory_at(f: Any, time: float, values: np.ndarray) -> float:
    return _interpolate(f, time, f.result.trajectory.t, values)


def _controlled(f: Any) -> bool:
    """Whether a control loop flew (the loop logs `estimated_height`)."""
    return "estimated_height" in f.result.trajectory.aux


def _control_value(f: Any, get: Callable[[Any], Any]) -> Any:
    return get(f.scenario.control) if _controlled(f) else None


def _sensor_rate(f: Any, sensor: str) -> float | None:
    return _control_value(f, lambda c: getattr(c, sensor).sample_rate_hz or c.sample_rate_hz)


def _max_extension(f: Any) -> float | None:
    extension = f.result.trajectory.aux.get("airbrake_extension")
    return None if extension is None else float(np.max(extension))


def _estimate_error(f: Any, name: str, truth: np.ndarray) -> float | None:
    """RMS of (estimated - true) over the samples where the loop still had an estimate."""
    if not _controlled(f):
        return None
    estimated = f.result.trajectory.aux[name][0]
    known = np.isfinite(estimated)
    return float(np.sqrt(np.mean((estimated[known] - truth[known]) ** 2)))


def _true_height(f: Any) -> np.ndarray:
    altitude = f.result.trajectory.altitude[0]
    return altitude - altitude[0]


def _true_speed_up(f: Any) -> np.ndarray:
    return -f.result.trajectory.y[0, :, 5]


# -- a flight -------------------------------------------------------------------------------------

_TIME = Column("time", "Time", "s", lambda f, t: t, ".2f")
_HEIGHT = Column("height", "Height", "m", lambda f, t: _at_time(f, t, "height"))
_SPEED = Column("speed", "Speed", "m/s", lambda f, t: _at_time(f, t, "speed"))
_MACH = Column("mach", "Mach", "-", lambda f, t: _at_time(f, t, "mach"), ".2f")

FLIGHT_SECTIONS: tuple[Section, ...] = (
    Section(
        "summary",
        "Flight summary",
        rows=(
            Row("apogee_agl", "Apogee above the pad", "m", lambda f: f.result.apogee_agl[0]),
            Row(
                "apogee_time",
                "Time of apogee",
                "s",
                lambda f: f.result.metrics["apogee_time"],
                ".2f",
            ),
            Row("max_speed", "Max speed over the ground", "m/s", lambda f: np.max(f.history.speed)),
            Row("max_mach", "Max Mach number", "-", lambda f: _peak(f.history.mach), ".2f"),
            Row(
                "max_acceleration",
                "Max acceleration before canopies",
                "g",
                _max_acceleration,
            ),
            Row(
                "rail_exit_speed",
                "Rail exit speed",
                "m/s",
                lambda f: f.result.metrics.get("rail_exit_speed"),
            ),
            Row(
                "landing_range",
                "Landing distance from the pad",
                "m",
                lambda f: _landing(f, "ground_range"),
            ),
            Row("landing_speed", "Landing speed", "m/s", lambda f: _landing(f, "speed")),
            Row("flight_time", "Flight time", "s", lambda f: _landing(f, "time")),
        ),
    ),
    Section(
        "launch",
        "Launch and rail",
        rows=(
            Row("latitude", "Latitude", "deg", lambda f: f.scenario.site.latitude, ".4f"),
            Row("longitude", "Longitude", "deg", lambda f: f.scenario.site.longitude, ".4f"),
            Row(
                "elevation",
                "Pad elevation above sea level",
                "m",
                lambda f: f.scenario.site.elevation,
            ),
            Row("rail_length", "Rail length", "m", lambda f: f.scenario.site.rail_length, ".2f"),
            Row(
                "rail_elevation", "Rail elevation", "deg", lambda f: f.scenario.site.rail_elevation
            ),
            Row(
                "rail_azimuth",
                "Rail azimuth (from North)",
                "deg",
                lambda f: f.scenario.site.rail_azimuth,
            ),
            Row("liftoff_mass", "Mass at ignition", "kg", lambda f: f.history.mass[0], ".3f"),
            Row(
                "thrust_to_weight",
                "Thrust / weight at ignition",
                "-",
                lambda f: f.history.thrust[0] / (f.history.mass[0] * STANDARD_GRAVITY_M_S2),
                ".2f",
            ),
            Row(
                "rail_exit_time", "Rail exit time", "s", lambda f: f.event_time("rail_exit"), ".3f"
            ),
            Row(
                "rail_exit_speed",
                "Rail exit speed",
                "m/s",
                lambda f: f.result.metrics.get("rail_exit_speed"),
            ),
        ),
    ),
    Section(
        "motor",
        "Motor",
        rows=(
            Row("dry_mass", "Dry mass", "kg", lambda f: f.scenario.rocket.dry_mass, ".3f"),
            Row(
                "propellant_mass",
                "Propellant mass",
                "kg",
                lambda f: f.scenario.motor.propellant_mass,
                ".3f",
            ),
            Row("burn_time", "Burn time", "s", lambda f: f.scenario.motor.burn_time, ".2f"),
            Row("max_thrust", "Max thrust", "N", lambda f: np.max(f.history.thrust)),
            # these three are the data sheet's: no pressure correction, unlike the max thrust
            Row("total_impulse", "Total impulse of the thrust curve", "N s", _total_impulse),
            Row(
                "average_thrust",
                "Average thrust of the thrust curve",
                "N",
                lambda f: _total_impulse(f) / f.scenario.motor.burn_time,
            ),
            Row(
                "specific_impulse",
                "Specific impulse of the thrust curve",
                "s",
                _specific_impulse,
            ),
            Row(
                "burnout_height",
                "Height at burnout",
                "m",
                lambda f: _at_time(f, f.scenario.motor.burn_time, "height"),
            ),
            Row(
                "burnout_speed",
                "Speed at burnout",
                "m/s",
                lambda f: _at_time(f, f.scenario.motor.burn_time, "speed"),
            ),
        ),
    ),
    Section(
        "trajectory",
        "Trajectory and events",
        rows=(
            Row(
                "apogee_altitude",
                "Apogee above sea level",
                "m",
                lambda f: f.result.metrics["apogee"],
            ),
            Row("apogee_agl", "Apogee above the pad", "m", lambda f: f.result.apogee_agl[0]),
            Row("max_speed", "Max speed over the ground", "m/s", lambda f: np.max(f.history.speed)),
            Row("run_time", "Time simulated", "s", lambda f: f.history.t[-1], ".2f"),
        ),
        table=Table(
            columns=(
                _TIME,
                _HEIGHT,
                Column(
                    "downrange",
                    "Downrange",
                    "m",
                    lambda f, t: _trajectory_at(f, t, f.result.trajectory.downrange[0]),
                ),
                _SPEED,
                Column(
                    "climb_rate",
                    "Climb rate",
                    "m/s",
                    lambda f, t: _trajectory_at(f, t, -f.result.trajectory.y[0, :, 5]),
                ),
                _MACH,
            ),
            lines=_event_lines,
        ),
    ),
    Section(
        "aero",
        "Aerodynamics along the flight",
        rows=(
            Row(
                "reference_area",
                "Reference area",
                "m^2",
                lambda f: f.scenario.rocket.reference_area,
                ".5f",
            ),
            Row("max_mach", "Max Mach number", "-", lambda f: _peak(f.history.mach), ".2f"),
            Row(
                "max_mach_time",
                "Time of max Mach number",
                "s",
                lambda f: _max_time(f, f.history.mach),
                ".2f",
            ),
            Row(
                "max_dynamic_pressure",
                "Max dynamic pressure",
                "Pa",
                lambda f: np.max(f.history.dynamic_pressure),
                ".0f",
            ),
            Row(
                "max_dynamic_pressure_time",
                "Time of max dynamic pressure",
                "s",
                lambda f: _max_time(f, f.history.dynamic_pressure),
                ".2f",
            ),
            Row("max_body_drag", "Max drag of the body", "N", lambda f: np.max(f.history.drag)),
            Row(
                "chute_drag_landing",
                "Drag of the canopies at touch-down",
                "N",
                _chute_drag_at_landing,
            ),
        ),
        table=Table(
            columns=(
                _TIME,
                _HEIGHT,
                Column("air_speed", "Air speed", "m/s", lambda f, t: _at_time(f, t, "air_speed")),
                _MACH,
                Column(
                    "dynamic_pressure",
                    "Dyn. press.",
                    "Pa",
                    lambda f, t: _at_time(f, t, "dynamic_pressure"),
                    ".0f",
                ),
                Column(
                    "drag_coefficient",
                    "Body Cd",
                    "-",
                    lambda f, t: _at_time(f, t, "drag_coefficient"),
                    ".3f",
                ),
                Column("drag", "Body drag", "N", lambda f, t: _at_time(f, t, "drag")),
                Column("chute_drag", "Chute drag", "N", lambda f, t: _at_time(f, t, "chute_drag")),
                Column(
                    "actuator_force", "Actuator", "N", lambda f, t: _at_time(f, t, "actuator_force")
                ),
            ),
            lines=_aero_lines,
        ),
    ),
    Section(
        "landing",
        "Landing",
        rows=(
            Row("time", "Time of touch-down", "s", lambda f: _landing(f, "time"), ".2f"),
            Row("north", "North of the pad", "m", lambda f: _landing(f, "north")),
            Row("east", "East of the pad", "m", lambda f: _landing(f, "east")),
            Row(
                "ground_range", "Distance from the pad", "m", lambda f: _landing(f, "ground_range")
            ),
            Row("bearing", "Bearing from the pad (from North)", "deg", _bearing_deg, ".0f"),
            Row("speed", "Speed at touch-down", "m/s", lambda f: _landing(f, "speed")),
        ),
    ),
    Section(
        "control",
        "Control (n/a without a control loop)",
        rows=(
            Row("law", "Law", "", lambda f: f.scenario.control.law, ""),
            Row(
                "rate",
                "Controller starts a computation every",
                "Hz",
                lambda f: _control_value(f, lambda c: c.sample_rate_hz),
            ),
            Row(
                "latency",
                "Its result arrives after",
                "s",
                lambda f: _control_value(f, lambda c: c.latency),
                ".2f",
            ),
            Row(
                "accelerometer_rate",
                "Accelerometer rate",
                "Hz",
                lambda f: _sensor_rate(f, "accelerometer"),
            ),
            Row("barometer_rate", "Barometer rate", "Hz", lambda f: _sensor_rate(f, "barometer")),
            Row("max_extension", "Largest brake extension", "-", _max_extension, ".2f"),
            Row(
                "height_error",
                "Estimated minus true height (RMS)",
                "m",
                lambda f: _estimate_error(f, "estimated_height", _true_height(f)),
                ".2f",
            ),
            Row(
                "speed_error",
                "Estimated minus true speed (RMS)",
                "m/s",
                lambda f: _estimate_error(f, "estimated_speed", _true_speed_up(f)),
                ".2f",
            ),
        ),
    ),
    Section(
        "models",
        "Models and run",
        rows=(
            Row("dynamics", "Dynamics", "", lambda f: f.scenario.dynamics, ""),
            Row(
                "atmosphere",
                "Atmosphere",
                "",
                lambda f: f.result.provenance.model_selection["atmosphere"],
                "",
            ),
            Row("wind", "Wind", "", lambda f: f.result.provenance.model_selection["wind"], ""),
            Row(
                "aerodynamics",
                "Aerodynamics",
                "",
                lambda f: f.result.provenance.model_selection["aerodynamics"],
                "",
            ),
            Row(
                "gravity",
                "Gravity (magnitude, direction)",
                "",
                _gravity_models,
                "",
            ),
            Row(
                "recovery",
                "Parachutes",
                "",
                lambda f: len(f.scenario.recovery.parachutes) if f.scenario.recovery else 0,
                "d",
            ),
            Row("integrator", "Integrator", "", lambda f: f.result.provenance.integrator_name, ""),
            Row("step", "Step", "s", lambda f: f.result.provenance.step_size, ".3f"),
            Row("seed", "Seed", "", lambda f: f.result.provenance.seed, "d"),
            Row(
                "version", "Package version", "", lambda f: f.result.provenance.package_version, ""
            ),
        ),
    ),
)


# -- a Monte Carlo study --------------------------------------------------------------------------

#: name -> (label with unit, format); the order is the order of every statistics table.
MC_METRICS: dict[str, tuple[str, str]] = {
    "apogee_agl": ("Apogee above the pad [m]", ".1f"),
    "apogee_time": ("Time of apogee [s]", ".2f"),
    "max_speed": ("Max speed [m/s]", ".1f"),
    "max_mach": ("Max Mach number [-]", ".2f"),
    "rail_exit_speed": ("Rail exit speed [m/s]", ".1f"),
    "landing_north": ("Landing north [m]", ".1f"),
    "landing_east": ("Landing east [m]", ".1f"),
    "landing_range": ("Landing distance [m]", ".1f"),
    "flight_time": ("Flight time [s]", ".1f"),
    "landing_speed": ("Landing speed [m/s]", ".1f"),
}
_MC_SUMMARY_METRICS = ("apogee_agl", "max_speed", "landing_range", "flight_time", "landing_speed")

#: Failed samples listed in the console (all are in the result).
MC_FAILURES_SHOWN = 10


def _stat(name: str) -> Callable[[Any, Any], float]:
    return lambda mc, metric: getattr(mc.result.statistics[metric], name)


def _metric_lines(names: tuple[str, ...]) -> Callable[[Any], list[Line]]:
    return lambda mc: [Line(MC_METRICS[n][0], n, MC_METRICS[n][1]) for n in names]


_STATISTIC_COLUMNS = (
    Column("count", "N", "", _stat("count"), "d"),
    Column("mean", "Mean", "", _stat("mean"), per_line=True),
    Column("std", "Std", "", _stat("std"), per_line=True),
    Column("std_error", "Std err", "", _stat("std_error"), per_line=True),
    Column("p5", "5 %", "", _stat("p5"), per_line=True),
    Column("median", "Median", "", _stat("median"), per_line=True),
    Column("p95", "95 %", "", _stat("p95"), per_line=True),
)


def _input_lines(mc: Any) -> list[Line]:
    lines = []
    for path, spec in mc.result.distributions.items():
        ((name, parameters),) = spec.items()
        kind = "factor" if DISTRIBUTIONS[name].relative else "value"
        lines.append(Line(f"{path}  {name}{parameters}  ({kind})", path))
    return lines


def _failure_lines(mc: Any) -> list[Line]:
    return [Line(f"sample {s.index}", s) for s in mc.result.failed[:MC_FAILURES_SHOWN]]


def _std(values: np.ndarray) -> float:
    """Sample standard deviation; NaN for a single value (no spread to speak of)."""
    return float(np.std(values, ddof=1)) if values.size > 1 else np.nan


def _landing_scatter(field: str, scale: float = 1.0) -> Callable[[Any], float | None]:
    return lambda mc: (
        None if mc.result.landing is None else scale * getattr(mc.result.landing, field)
    )


MONTE_CARLO_SECTIONS: tuple[Section, ...] = (
    Section(
        "summary",
        "Monte Carlo summary",
        rows=(
            Row("samples", "Samples", "", lambda mc: mc.result.samples, "d"),
            Row("succeeded", "Flown", "", lambda mc: mc.result.succeeded, "d"),
            Row("failed", "Failed", "", lambda mc: len(mc.result.failed), "d"),
            Row("not_landed", "Flown, but not landed", "", lambda mc: mc.result.not_landed, "d"),
            Row("seed", "Seed", "", lambda mc: mc.result.seed, "d"),
        ),
        table=Table(_STATISTIC_COLUMNS, _metric_lines(_MC_SUMMARY_METRICS)),
    ),
    Section(
        "statistics",
        "Statistics of every metric",
        table=Table(_STATISTIC_COLUMNS, _metric_lines(tuple(MC_METRICS))),
    ),
    Section(
        "inputs",
        "Dispersed inputs, as drawn",
        table=Table(
            columns=(
                Column("mean", "Mean", "", lambda mc, path: np.mean(mc.result.inputs[path]), ".4g"),
                Column("std", "Std", "", lambda mc, path: _std(mc.result.inputs[path]), ".4g"),
                Column("min", "Min", "", lambda mc, path: np.min(mc.result.inputs[path]), ".4g"),
                Column("max", "Max", "", lambda mc, path: np.max(mc.result.inputs[path]), ".4g"),
            ),
            lines=_input_lines,
        ),
    ),
    Section(
        "landing",
        "Landing scatter (1-sigma ellipse of the landing points)",
        rows=(
            Row(
                "count", "Landings", "", lambda mc: mc.result.statistics["landing_range"].count, "d"
            ),
            Row(
                "ellipse",
                "Ellipse",
                "",
                lambda mc: (
                    "computed" if mc.result.landing else f"needs {MIN_LANDINGS_FOR_ELLIPSE}+"
                ),
                "",
            ),
            Row("mean_north", "Mean North", "m", _landing_scatter("mean_north")),
            Row("mean_east", "Mean East", "m", _landing_scatter("mean_east")),
            Row("semi_major", "Semi-major axis (1 sigma)", "m", _landing_scatter("semi_major")),
            Row("semi_minor", "Semi-minor axis (1 sigma)", "m", _landing_scatter("semi_minor")),
            Row(
                "bearing",
                "Major axis bearing (from North)",
                "deg",
                _landing_scatter("bearing"),
                ".0f",
            ),
            Row(
                "semi_major_95",
                "Semi-major axis, 95 % (Gaussian)",
                "m",
                _landing_scatter("semi_major", ELLIPSE_95_SCALE),
            ),
            Row(
                "semi_minor_95",
                "Semi-minor axis, 95 % (Gaussian)",
                "m",
                _landing_scatter("semi_minor", ELLIPSE_95_SCALE),
            ),
        ),
    ),
    Section(
        "failures",
        f"Failed samples (first {MC_FAILURES_SHOWN})",
        table=Table(
            columns=(Column("reason", "Reason", "", lambda mc, failed: failed.reason, ""),),
            lines=_failure_lines,
        ),
    ),
)
