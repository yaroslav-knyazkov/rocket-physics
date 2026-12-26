"""L5 optional impure sidecar: result -> human form (markdown/text, CSV, matplotlib Figure
objects).

Nothing in L0-L4 may import this package (Seam 4). Making a figure needs the `plots` extra;
importing the package and everything else does not.

`FlightInfo` and `MonteCarloInfo` print a flight or a study; `layout.py` is the one file that
defines what they print. `csv_export.py` writes them as CSV files, `plots.py` draws them."""

from rocket_physics.presentation.csv_export import (
    flight_columns,
    sensor_tables,
    write_flight_csv,
    write_sample_csvs,
    write_sensor_csvs,
    write_study_csv,
)
from rocket_physics.presentation.flight_info import FlightInfo
from rocket_physics.presentation.input_panels import InputData
from rocket_physics.presentation.input_plots import (
    plot_input_atmosphere,
    plot_input_axial_multiplier,
    plot_input_centre_of_mass,
    plot_input_centre_of_pressure,
    plot_input_drag,
    plot_input_inertia,
    plot_input_mass,
    plot_input_normal_force,
    plot_input_normal_force_alpha,
    plot_input_static_margin,
    plot_input_thrust,
    plot_input_wind,
    plot_inputs_aerodynamics_dashboard,
    plot_inputs_environment_dashboard,
    plot_inputs_mass_dashboard,
    plot_inputs_overview_dashboard,
    plot_inputs_propulsion_dashboard,
)
from rocket_physics.presentation.monte_carlo_info import MonteCarloInfo
from rocket_physics.presentation.plot_style import save_figure
from rocket_physics.presentation.plots import (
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
)
from rocket_physics.presentation.sensitivity import Sensitivity, metric_sensitivity

__all__ = [
    "FlightInfo",
    "InputData",
    "MonteCarloInfo",
    "Sensitivity",
    "flight_columns",
    "metric_sensitivity",
    "plot_acceleration",
    "plot_altitude",
    "plot_apogee_histogram",
    "plot_drag_coefficient_mach",
    "plot_forces_dashboard",
    "plot_ground_track",
    "plot_input_atmosphere",
    "plot_input_axial_multiplier",
    "plot_input_centre_of_mass",
    "plot_input_centre_of_pressure",
    "plot_input_drag",
    "plot_input_inertia",
    "plot_input_mass",
    "plot_input_normal_force",
    "plot_input_normal_force_alpha",
    "plot_input_static_margin",
    "plot_input_thrust",
    "plot_input_wind",
    "plot_inputs_aerodynamics_dashboard",
    "plot_inputs_environment_dashboard",
    "plot_inputs_mass_dashboard",
    "plot_inputs_overview_dashboard",
    "plot_inputs_propulsion_dashboard",
    "plot_landing_scatter",
    "plot_mach",
    "plot_monte_carlo_dashboard",
    "plot_motion_dashboard",
    "plot_overview_dashboard",
    "plot_position_dashboard",
    "plot_sensitivity",
    "plot_side_profile",
    "plot_speed",
    "plot_states_dashboard",
    "plot_thrust_drag",
    "save_figure",
    "sensor_tables",
    "write_flight_csv",
    "write_sample_csvs",
    "write_sensor_csvs",
    "write_study_csv",
]
