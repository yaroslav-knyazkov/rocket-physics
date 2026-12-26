"""The one table of column names and units of the exported data.

A name that is not here is still exported, under its own name and without a unit."""

from __future__ import annotations

#: Source name (state field, aux entry, history field or metric) -> (unit, column names). The
#: names apply when there are as many as the quantity is wide; `()` keeps the source name.
QUANTITIES: dict[str, tuple[str, tuple[str, ...]]] = {
    "t": ("s", ()),
    "pos": ("m", ("x_N", "x_E", "x_D")),
    "vel": ("m/s", ("v_N", "v_E", "v_D")),
    "quat": ("-", ("q_0", "q_1", "q_2", "q_3")),  # scalar first (dynamics/attitude.py)
    "omega": ("rad/s", ("omega_x", "omega_y", "omega_z")),  # rocket axes
    "mass": ("kg", ()),
    "altitude": ("m", ("altitude_msl",)),
    "height": ("m", ("altitude_agl",)),
    "speed": ("m/s", ()),
    "air_speed": ("m/s", ()),
    "mach": ("-", ()),
    "dynamic_pressure": ("Pa", ()),
    "drag_coefficient": ("-", ()),
    "drag": ("N", ("body_drag",)),
    "chute_drag": ("N", ()),
    "actuator_force": ("N", ()),
    "thrust": ("N", ()),
    "acceleration": ("m/s^2", ()),
    "axis_elevation": ("rad", ()),
    "axis_azimuth": ("rad", ()),
    "chute_cd_area": ("m^2", ()),
    # rigid-body flights (planar, 6DOF); angles of attack from the air-relative velocity
    "alpha": ("rad", ()),
    "beta": ("rad", ()),
    "alpha_total": ("rad", ()),
    "x_cg": ("m", ()),  # aft of the nose
    "x_cp": ("m", ()),
    "static_margin": ("cal", ()),
    "pitch_moment": ("N m", ()),
    "pitch_rate": ("rad/s", ()),
    "crosswind_dropped": ("m/s", ()),
    "out_of_plane_force": ("N", ()),
    "estimated_height": ("m", ()),
    "estimated_speed": ("m/s", ()),
    "airbrake_extension": ("-", ()),
    "apogee_agl": ("m", ()),
    "apogee_time": ("s", ()),
    "max_speed": ("m/s", ()),
    "max_mach": ("-", ()),
    "rail_exit_speed": ("m/s", ()),
    "landing_north": ("m", ()),
    "landing_east": ("m", ()),
    "landing_range": ("m", ()),
    "flight_time": ("s", ()),
    "landing_speed": ("m/s", ()),
}

# The avionics loop's estimate (`simulations/avionics/loop.py`), one scalar column each.
for _prefix, _unit, _suffixes in (
    ("est_position", "m", "ned"),
    ("est_velocity", "m/s", "ned"),
    ("est_q", "-", "0123"),
    ("est_accel_bias", "m/s^2", "xyz"),
    ("est_gyro_bias", "rad/s", "xyz"),
    ("est_position_std", "m", "ned"),
    ("est_velocity_std", "m/s", "ned"),
    ("est_attitude_std", "rad", "xyz"),
):
    for _suffix in _suffixes:
        QUANTITIES[f"{_prefix}_{_suffix}"] = (_unit, ())
QUANTITIES |= {
    "est_axis_elevation": ("rad", ()),
    "est_axis_azimuth": ("rad", ()),
    "est_roll": ("rad", ()),
}

#: Scenario path of a dispersed value -> unit; `*` stands for a list index.
INPUT_UNITS: dict[str, str] = {
    "rocket.dry_mass": "kg",
    "motor.propellant_mass": "kg",
    "motor.nozzle_exit_area": "m^2",
    "motor.reference_pressure": "Pa",
    "site.latitude": "deg",
    "site.longitude": "deg",
    "site.elevation": "m",
    "site.rail_length": "m",
    "site.rail_azimuth": "deg",
    "site.rail_elevation": "deg",
    "site.rail_friction": "-",
    "recovery.parachutes.*.drag_coefficient": "-",
    "recovery.parachutes.*.area": "m^2",
    "recovery.parachutes.*.delay": "s",
    "recovery.parachutes.*.height": "m",
}


def header(name: str, unit: str | None) -> str:
    return name if unit is None else f"{name} [{unit}]"
