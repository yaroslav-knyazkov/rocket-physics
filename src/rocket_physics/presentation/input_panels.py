"""The panels of what a scenario feeds the simulation, each drawn onto an `Axes`;
`input_plots.py` arranges them into figures.

`InputData` asks the very models and seams the flight is built from (`simulations/
scenario_models.py`: the aero, atmosphere, wind and thrust models, the mass properties, the
axial coefficient and the normal-force data of the rigid body), so a panel shows what the run
will see and there is no second formula. A data line has a `gid` that names it."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from typing import TYPE_CHECKING, Any

import numpy as np

import rocket_physics.api as api
from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.loads import AxialAero, RigidBodyModels
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.models.aerodynamics.openrocket.axial import (
    axial_multiplier as axial_multiplier_curve,
)
from rocket_physics.models.aerodynamics.openrocket.normal_force import (
    SUBSONIC_END_MACH,
    SUPERSONIC_START_MACH,
)
from rocket_physics.presentation.plot_style import GRID, INK, MUTED, style, title
from rocket_physics.simulations.scenario_models import (
    ScenarioModels,
    resolve_scenario_models,
    rigid_body_from_scenario,
)

if TYPE_CHECKING:
    from matplotlib.axes import Axes

#: Angles of attack (degrees) of the drag family.
ALPHAS_DEG = (0.0, 2.0, 5.0, 10.0)
#: Angles of attack (degrees) of the normal-force and centre-of-pressure families.
NORMAL_ALPHAS_DEG = (2.0, 5.0, 10.0, 20.0)
#: The transonic band as the build-up has it: from where its subsonic fin slope ends
#: (`SUBSONIC_END_MACH`) to where the supersonic one starts (`SUPERSONIC_START_MACH`), joined by
#: OpenRocket's quartic in between (the C_N_alpha curve changes character at both edges). Read from
#: the model, not chosen here.
TRANSONIC = (SUBSONIC_END_MACH, SUPERSONIC_START_MACH)
_POINTS = 301


class InputData:
    """The inputs of a scenario, as the simulation would use them.

    `axial` replaces the axial coefficient `C_A(Ma, alpha)` of the rigid body (for example a
    `TableAxialAero`, a CFD table), as it would in a flight built by hand; by default it is the
    one of the scenario. `ceiling_m` is how far above the pad the atmosphere and the wind are
    shown, `mach_max` the end of the Mach axis (the build-up is valid to Mach 3). A Mach number
    the data does not cover is a gap in the line (NaN), not an error."""

    def __init__(
        self,
        config: Mapping[str, Any] | Scenario,
        *,
        axial: AxialAero | None = None,
        ceiling_m: float = 6000.0,
        mach_max: float = 3.0,
    ) -> None:
        if ceiling_m <= 0.0 or mach_max <= 0.0:
            raise ConfigError("ceiling_m and mach_max must be positive")
        self.scenario = api.validate(config)
        self.models: ScenarioModels = resolve_scenario_models(
            self.scenario, api._get_model_registry()
        )
        self.rigid: RigidBodyModels | None = (
            None
            if self.scenario.dynamics == "point"
            else rigid_body_from_scenario(self.scenario, self.models)
        )
        self.axial = (
            axial if axial is not None else None if self.rigid is None else self.rigid.axial
        )
        self.ceiling_m = ceiling_m
        self.mach = np.linspace(0.0, mach_max, _POINTS)

    @property
    def liftoff_mass(self) -> float:
        return self.scenario.rocket.dry_mass + self.scenario.motor.propellant_mass

    @property
    def burn_time(self) -> float:
        return self.scenario.motor.burn_time

    def require_rigid(self, what: str) -> RigidBodyModels:
        if self.rigid is None:
            raise ConfigError(
                f"{what} needs rigid-body dynamics ('planar' or '6dof'); this scenario is a "
                "point mass"
            )
        return self.rigid

    def times(self) -> np.ndarray:
        """From ignition to a fifth of the burn time past burnout."""
        return np.linspace(0.0, 1.2 * self.burn_time, 241)

    def mass(self, t: np.ndarray) -> np.ndarray:
        """The mass state: liftoff mass less the integral of the model's burn rate."""
        rate = np.asarray([float(self.models.mass_flow_rate(float(s))) for s in t])
        used = np.concatenate([[0.0], np.cumsum(0.5 * (rate[1:] + rate[:-1]) * np.diff(t))])
        return np.maximum(self.liftoff_mass - used, self.scenario.rocket.dry_mass)

    def altitudes(self) -> np.ndarray:
        """Above sea level, from the pad up."""
        elevation = self.scenario.site.elevation
        return np.linspace(elevation, elevation + self.ceiling_m, 121)

    def heights(self) -> np.ndarray:
        """Above the pad."""
        return np.linspace(0.0, self.ceiling_m, 121)

    def over_mach(self, function: Callable[[np.ndarray], Any]) -> list[np.ndarray]:
        """`function(mach)` (one array or a tuple of them) along the Mach axis; NaN where the
        model refuses a Mach number."""
        try:
            return _as_list(function(self.mach))
        except ModelError:
            pass
        rows = []
        for m in self.mach:
            try:
                rows.append(
                    [np.asarray(v, dtype=float)[0] for v in _as_list(function(np.array([m])))]
                )
            except ModelError:
                rows.append(None)
        width = next((len(row) for row in rows if row is not None), 1)
        return [np.array([np.nan if row is None else row[i] for row in rows]) for i in range(width)]

    def drag_coefficient(self) -> np.ndarray:
        """`C_D0(Ma)`, the drag of the bare body at zero angle of attack."""
        return self.over_mach(self.models.body.drag_coefficient)[0]

    def axial_coefficient(self, alpha_deg: float) -> np.ndarray:
        """`C_A(Ma, alpha)` at one angle of attack, from the axial seam of the rigid body."""
        axial = self.axial
        if axial is None:
            raise ConfigError("the axial coefficient needs rigid-body dynamics or an `axial` table")
        alpha = np.radians(alpha_deg)
        return self.over_mach(lambda m: axial(m, np.full_like(m, alpha)))[0]

    def normal_slope(self) -> tuple[np.ndarray, np.ndarray]:
        """`(C_N_alpha per rad, x_cp in m aft of the nose)` along Mach, small angle."""
        lifting = self.require_rigid("the normal-force data").lifting
        slope, x_cp = self.over_mach(lifting.normal_slope)
        return slope, x_cp

    def normal_force(self, alpha_deg: float) -> tuple[np.ndarray, np.ndarray]:
        """`(C_N, x_cp in m aft of the nose)` along Mach at one angle of attack."""
        lifting = self.require_rigid("the normal force").lifting
        alpha = np.radians(alpha_deg)
        c_n, x_cp = self.over_mach(lambda m: lifting.normal_force(m, np.full_like(m, alpha)))
        return c_n, x_cp

    def wind_axis_drag(self, alpha_deg: float) -> np.ndarray:
        """`C_D = C_A cos(alpha) + C_N sin(alpha)` along Mach: the drag along the wind that the
        axial and the normal force of the rigid body add up to."""
        alpha = np.radians(alpha_deg)
        c_n, _ = self.normal_force(alpha_deg)
        return self.axial_coefficient(alpha_deg) * np.cos(alpha) + c_n * np.sin(alpha)

    def centre_of_mass(self, mass: np.ndarray) -> np.ndarray:
        return np.asarray(self.require_rigid("the centre of mass").mass.at(mass)[0])

    def inertia(self, mass: np.ndarray) -> np.ndarray:
        """`(len, 3)` principal moments (roll, pitch, yaw) about the instantaneous CG."""
        tensor = self.require_rigid("the inertia").mass.at(mass)[1]
        return np.stack([tensor[..., i, i] for i in range(3)], axis=-1)


def _as_list(value: Any) -> list[np.ndarray]:
    items = value if isinstance(value, tuple) else (value,)
    return [np.asarray(item, dtype=float) for item in items]


# -- helpers ------------------------------------------------------------------------------------


def _regimes(ax: Axes, mach_max: float) -> None:
    """Shade the transonic band and mark Mach 1; the regimes are named along the top."""
    low, high = TRANSONIC
    ax.axvspan(low, high, color=GRID, alpha=0.6, zorder=0, linewidth=0)
    ax.set_xlim(0.0, mach_max)
    transform = ax.get_xaxis_transform()
    for x, text in (
        (low / 2, "subsonic"),
        ((low + high) / 2, "transonic"),
        (high + 0.5, "supersonic"),
    ):
        if x < mach_max:
            ax.text(
                x,
                0.02,
                text,
                transform=transform,
                ha="center",
                va="bottom",
                color=MUTED,
                fontsize=8,
            )


def _mach_axis(ax: Axes, data: InputData, heading: str, ylabel: str) -> None:
    style(ax)
    title(ax, heading)
    ax.set_xlabel("Mach number [-]")
    ax.set_ylabel(ylabel)
    _regimes(ax, float(data.mach[-1]))


def _time_axis(ax: Axes, data: InputData, heading: str, ylabel: str) -> None:
    style(ax)
    title(ax, heading)
    ax.set_xlabel("Time [s]")
    ax.set_ylabel(ylabel)
    ax.axvline(data.burn_time, color=MUTED, linewidth=0.8, linestyle="--", label="burnout")


def _altitude_axis(ax: Axes, heading: str, xlabel: str, ylabel: str = "Altitude [m]") -> None:
    style(ax)
    title(ax, heading)
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)


# -- aerodynamics -------------------------------------------------------------------------------


def drag(ax: Axes, data: InputData) -> None:
    """`C_D0` of the point-mass drag and, for a rigid body, the drag along the wind
    `C_A(Ma, alpha) cos(alpha) + C_N(Ma, alpha) sin(alpha)` at a few angles of attack (the rise
    with the angle comes mostly from the normal force). Without a lifting model (a point-mass
    scenario with an `axial` table) the axial coefficient alone is drawn."""
    _mach_axis(ax, data, "Drag coefficient", "C_D [-]")
    ax.plot(data.mach, data.drag_coefficient(), color=INK, linewidth=2.2, gid="c_d0", label="C_D0")
    if data.axial is not None:
        for alpha in ALPHAS_DEG:
            if data.rigid is None:
                values, label = data.axial_coefficient(alpha), f"axial, alpha = {alpha:g} deg"
            else:
                values, label = data.wind_axis_drag(alpha), f"alpha = {alpha:g} deg"
            ax.plot(
                data.mach,
                values,
                linewidth=1.3,
                linestyle="--",
                gid=f"c_d_alpha_{alpha:g}deg",
                label=label,
            )
    ax.legend(frameon=False, fontsize=8, loc="upper right")


def normal_force(ax: Axes, data: InputData) -> None:
    slope, _ = data.normal_slope()
    _mach_axis(ax, data, "Normal-force slope", "C_N_alpha [1/rad]")
    ax.plot(data.mach, slope, gid="c_n_alpha")


def normal_force_alpha(ax: Axes, data: InputData) -> None:
    """`C_N(Ma, alpha)` at a few angles of attack: body lift, Galejs body lift and the fins, which
    stall at 20 degrees."""
    data.require_rigid("the normal force")
    _mach_axis(ax, data, "Normal force at angle of attack", "C_N [-]")
    for alpha in NORMAL_ALPHAS_DEG:
        ax.plot(
            data.mach,
            data.normal_force(alpha)[0],
            gid=f"c_n_alpha_{alpha:g}deg",
            label=f"alpha = {alpha:g} deg",
        )
    ax.legend(frameon=False, fontsize=8, loc="upper right")


def axial_multiplier(ax: Axes, data: InputData) -> None:
    """OpenRocket's `f(alpha)` of `C_A = f(alpha) C_D0`: 1 at zero angle, 1.3 at 17 degrees, 0 at
    90 degrees and negative beyond (tail first). It applies to the default axial model only: a
    user table replaces `C_A` altogether."""
    del data
    style(ax)
    title(ax, "Axial multiplier")
    ax.set_xlabel("Angle of attack [deg]")
    ax.set_ylabel("f(alpha) [-]")
    alpha = np.linspace(0.0, 180.0, 361)
    ax.plot(alpha, axial_multiplier_curve(np.radians(alpha)), gid="axial_multiplier")
    ax.axhline(0.0, color=MUTED, linewidth=0.8)
    ax.set_xlim(0.0, 180.0)


def centre_of_pressure(ax: Axes, data: InputData) -> None:
    """`x_cp` against Mach at small angle and at a few angles of attack (the Galejs body lift sits
    at the planform centroid, so the CP moves forward as the angle grows), with the CG at liftoff
    and at burnout for scale."""
    _, x_cp = data.normal_slope()
    _mach_axis(ax, data, "Centre of pressure", "Station aft of the nose [m]")
    ax.plot(data.mach, x_cp, gid="x_cp", label="CP, small angle")
    for alpha in NORMAL_ALPHAS_DEG[1:3]:
        ax.plot(
            data.mach,
            data.normal_force(alpha)[1],
            linewidth=1.1,
            linestyle=":",
            gid=f"x_cp_alpha_{alpha:g}deg",
            label=f"CP, alpha = {alpha:g} deg",
        )
    for gid, mass, name in _burn_ends(data):
        ax.axhline(
            data.centre_of_mass(np.array([mass]))[0],
            linestyle="--",
            linewidth=1.0,
            color=MUTED,
            gid=f"x_cg_{gid}",
            label=f"CG {name}",
        )
    # below the axes: inside, the legend covers the CG lines and the regime labels
    ax.legend(frameon=False, fontsize=7, loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=3)


def static_margin(ax: Axes, data: InputData) -> None:
    """`(x_cp - x_cg) / d` against Mach (small angle), at liftoff and at burnout."""
    rigid = data.require_rigid("the static margin")
    _, x_cp = data.normal_slope()
    _mach_axis(ax, data, "Static margin", "Margin [calibres]")
    for gid, mass, name in _burn_ends(data):
        x_cg = data.centre_of_mass(np.array([mass]))[0]
        ax.plot(
            data.mach,
            (x_cp - x_cg) / rigid.reference_diameter,
            gid=f"static_margin_{gid}",
            label=name,
        )
    ax.axhline(0.0, color=MUTED, linewidth=0.8)
    ax.legend(frameon=False, fontsize=8, loc="best")


def _burn_ends(data: InputData) -> list[tuple[str, float, str]]:
    return [
        ("liftoff", data.liftoff_mass, "at liftoff"),
        ("burnout", data.scenario.rocket.dry_mass, "at burnout"),
    ]


# -- mass ---------------------------------------------------------------------------------------


def mass(ax: Axes, data: InputData) -> None:
    t = data.times()
    _time_axis(ax, data, "Mass", "Mass [kg]")
    ax.plot(t, data.mass(t), gid="mass")


def centre_of_mass(ax: Axes, data: InputData) -> None:
    t = data.times()
    x_cg = data.centre_of_mass(data.mass(t))
    _time_axis(ax, data, "Centre of mass", "Station aft of the nose [m]")
    ax.plot(t, x_cg, gid="x_cg")


def roll_inertia(ax: Axes, data: InputData) -> None:
    t = data.times()
    moments = data.inertia(data.mass(t))
    _time_axis(ax, data, "Roll inertia", "I_xx [kg m$^2$]")
    ax.plot(t, moments[:, 0], gid="i_roll")


def transverse_inertia(ax: Axes, data: InputData) -> None:
    """Pitch and yaw inertia about the CG (yaw dashed: it is the pitch curve for a round body)."""
    t = data.times()
    moments = data.inertia(data.mass(t))
    _time_axis(ax, data, "Pitch / yaw inertia", "I [kg m$^2$]")
    ax.plot(t, moments[:, 1], gid="i_pitch", label="pitch")
    ax.plot(t, moments[:, 2], gid="i_yaw", label="yaw", linestyle="--")
    ax.legend(frameon=False, fontsize=8)


# -- thrust -------------------------------------------------------------------------------------


def thrust(ax: Axes, data: InputData) -> None:
    """The thrust curve, and the pressure-corrected thrust at the pad if the motor has one."""
    t = data.times()
    force = np.asarray(data.models.thrust(t)) * np.ones_like(t)
    impulse = float(np.trapezoid(force, t))
    _time_axis(ax, data, "Thrust", "Thrust [N]")
    ax.plot(t, force, gid="thrust", label=f"curve, {impulse:.0f} N s")
    if data.models.thrust_at_altitude is not None:
        pad = np.full_like(t, data.scenario.site.elevation)
        corrected = np.asarray(data.models.thrust_at_altitude(t, pad))  # type: ignore[arg-type]
        ax.plot(
            t, corrected * np.ones_like(t), linestyle="--", gid="thrust_pad", label="at the pad"
        )
    ax.legend(frameon=False, fontsize=8)


def mass_flow(ax: Axes, data: InputData) -> None:
    """The propellant flow of the mass model (the slope of the mass panel)."""
    t = data.times()
    rate = np.asarray([float(data.models.mass_flow_rate(float(s))) for s in t])
    _time_axis(ax, data, "Propellant flow", "Flow [kg/s]")
    ax.plot(t, rate, gid="mass_flow")


def impulse(ax: Axes, data: InputData) -> None:
    """Total impulse delivered so far, from the thrust curve."""
    t = data.times()
    force = np.asarray(data.models.thrust(t)) * np.ones_like(t)
    delivered = np.concatenate([[0.0], np.cumsum(0.5 * (force[1:] + force[:-1]) * np.diff(t))])
    _time_axis(ax, data, "Impulse", "Impulse [N s]")
    ax.plot(t, delivered, gid="impulse")


# -- atmosphere ---------------------------------------------------------------------------------


def _atmosphere_panel(
    ax: Axes, data: InputData, field: str, heading: str, xlabel: str, scale: float = 1.0
) -> None:
    altitude = data.altitudes()
    values = getattr(data.models.atmosphere.state(altitude), field)
    _altitude_axis(ax, heading, xlabel)
    if values is None:
        raise ConfigError(f"the selected atmosphere does not give the {heading.lower()}")
    ax.plot(np.asarray(values) * scale * np.ones_like(altitude), altitude, gid=field)


def temperature(ax: Axes, data: InputData) -> None:
    _atmosphere_panel(ax, data, "ambient_temperature", "Temperature", "T [K]")


def pressure(ax: Axes, data: InputData) -> None:
    _atmosphere_panel(ax, data, "ambient_pressure", "Pressure", "p [kPa]", 1e-3)


def density(ax: Axes, data: InputData) -> None:
    _atmosphere_panel(ax, data, "density", "Density", "rho [kg/m$^3$]")


def speed_of_sound(ax: Axes, data: InputData) -> None:
    _atmosphere_panel(ax, data, "speed_of_sound", "Speed of sound", "a [m/s]")


# -- wind ---------------------------------------------------------------------------------------


def _wind(data: InputData) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """`(height, speed, direction it blows from, deg from North)` of the wind at ignition."""
    height = data.heights()
    air = np.asarray(
        data.models.air_velocity(0.0, np.stack([np.zeros_like(height)] * 2 + [-height], axis=-1))
    )
    north, east = air[:, 0], air[:, 1]
    speed = np.hypot(north, east)
    direction = np.where(speed > 0.0, np.degrees(np.arctan2(-east, -north)) % 360.0, np.nan)
    return height, speed, direction


def wind_speed(ax: Axes, data: InputData) -> None:
    height, speed, _ = _wind(data)
    _altitude_axis(ax, "Wind speed", "Speed [m/s]", "Height above the pad [m]")
    ax.plot(speed, height, gid="wind_speed")


def wind_direction(ax: Axes, data: InputData) -> None:
    """The direction the wind blows from, degrees from North; no line where the air is calm."""
    height, _, direction = _wind(data)
    _altitude_axis(
        ax, "Wind direction (from)", "Direction [deg from North]", "Height above the pad [m]"
    )
    ax.plot(direction, height, gid="wind_direction")
    if not np.isfinite(direction).any():
        ax.text(0.5, 0.5, "calm", transform=ax.transAxes, ha="center", va="center", color=MUTED)
    else:
        ax.set_xlim(0.0, 360.0)
        ax.set_xticks(range(0, 361, 90))
