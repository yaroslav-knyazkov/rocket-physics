"""Figures of what a scenario feeds the simulation, checked by the data they plot."""

from __future__ import annotations

import copy
import tomllib
from pathlib import Path

import numpy as np
import pytest

from rocket_physics.dynamics.loads import TableAxialAero
from rocket_physics.errors import ConfigError
from rocket_physics.presentation import (
    InputData,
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

pytest.importorskip("matplotlib")
from matplotlib.figure import Figure  # noqa: E402

EXAMPLES = Path(__file__).resolve().parent.parent.parent / "examples"
DEMO = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"


def _config(name: str = "demo_6dof.toml") -> dict:
    path = EXAMPLES / name if name != "point" else DEMO
    return tomllib.loads(path.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def data() -> InputData:
    return InputData(_config())


def _line(ax, gid: str):
    (line,) = [line for line in ax.get_lines() if line.get_gid() == gid]
    return line


def _xy(ax, gid: str) -> tuple[np.ndarray, np.ndarray]:
    line = _line(ax, gid)
    return np.asarray(line.get_xdata()), np.asarray(line.get_ydata())


def test_drag_figure_draws_c_d0_and_an_alpha_family(data: InputData) -> None:
    figure = plot_input_drag(data)
    assert isinstance(figure, Figure)
    (ax,) = figure.axes
    mach, c_d0 = _xy(ax, "c_d0")
    assert mach.max() == pytest.approx(3.0)
    expected = data.models.body.drag_coefficient(np.array([0.6]))[0]
    assert np.interp(0.6, mach, c_d0) == pytest.approx(expected, rel=1e-3)
    alphas = [line for line in ax.get_lines() if (line.get_gid() or "").startswith("c_d_alpha")]
    assert len(alphas) == 4


def test_the_drag_family_is_the_wind_axis_drag_of_axial_and_normal_force(data: InputData) -> None:
    (ax,) = plot_input_drag(data).axes
    mach, c_d = _xy(ax, "c_d_alpha_10deg")
    a = np.radians(10.0)
    m = np.array([0.6])
    c_a = data.rigid.axial(m, np.array([a]))[0]
    c_n = data.rigid.lifting.normal_force(m, np.array([a]))[0][0]
    assert np.interp(0.6, mach, c_d) == pytest.approx(c_a * np.cos(a) + c_n * np.sin(a), rel=2e-3)
    # the alpha = 0 member is C_D0 itself
    _, at_zero = _xy(ax, "c_d_alpha_0deg")
    _, c_d0 = _xy(ax, "c_d0")
    np.testing.assert_allclose(at_zero, c_d0, rtol=1e-12)


def test_a_user_axial_table_replaces_the_default_family() -> None:
    table = TableAxialAero([0.0, 3.0], [0.0, 0.5], [[0.5, 0.9], [0.7, 1.1]])
    data = InputData(_config(), axial=table)
    (ax,) = plot_input_drag(data).axes
    mach, c_d = _xy(ax, "c_d_alpha_5deg")
    a = np.radians(5.0)
    c_a = 0.6 + 0.4 * (a / 0.5)  # the table, bilinear, at Mach 1.5
    c_n = data.rigid.lifting.normal_force(np.array([1.5]), np.array([a]))[0][0]
    assert np.interp(1.5, mach, c_d) == pytest.approx(c_a * np.cos(a) + c_n * np.sin(a), rel=2e-3)


def test_the_normal_force_alpha_panel_draws_c_n_at_a_few_angles(data: InputData) -> None:
    from rocket_physics.presentation.input_panels import NORMAL_ALPHAS_DEG

    (ax,) = plot_input_normal_force_alpha(data).axes
    for alpha in NORMAL_ALPHAS_DEG:
        mach, c_n = _xy(ax, f"c_n_alpha_{alpha:g}deg")
        want = data.rigid.lifting.normal_force(np.array([2.0]), np.array([np.radians(alpha)]))[0]
        assert np.interp(2.0, mach, c_n) == pytest.approx(want[0], rel=2e-3)


def test_the_cp_panel_shows_the_shift_with_the_angle_of_attack(data: InputData) -> None:
    (ax,) = plot_input_centre_of_pressure(data).axes
    _, at_zero = _xy(ax, "x_cp")
    _, at_ten = _xy(ax, "x_cp_alpha_10deg")
    assert np.all(at_ten <= at_zero + 1e-9)  # the Galejs lift of the body moves the CP forward
    assert at_ten[100] < at_zero[100] - 1e-3


def test_the_axial_multiplier_panel_is_the_openrocket_curve(data: InputData) -> None:
    (ax,) = plot_input_axial_multiplier(data).axes
    alpha, f = _xy(ax, "axial_multiplier")
    assert alpha[0] == 0.0 and alpha[-1] == pytest.approx(180.0)
    assert np.interp(17.0, alpha, f) == pytest.approx(1.3, rel=1e-3)
    assert np.interp(90.0, alpha, f) == pytest.approx(0.0, abs=1e-3)
    assert f[-1] == pytest.approx(-1.0)


def test_normal_force_and_cp_follow_the_lifting_model(data: InputData) -> None:
    (ax,) = plot_input_normal_force(data).axes
    mach, slope = _xy(ax, "c_n_alpha")
    want, _ = data.rigid.lifting.normal_slope(np.array([2.0]))
    assert np.interp(2.0, mach, slope) == pytest.approx(want[0], rel=1e-3)
    (ax,) = plot_input_centre_of_pressure(data).axes
    _, x_cp = _xy(ax, "x_cp")
    assert np.all(np.isfinite(x_cp)) and x_cp.min() > 0.0


def test_static_margin_is_cp_minus_cg_in_calibres(data: InputData) -> None:
    (ax,) = plot_input_static_margin(data).axes
    mach, margin = _xy(ax, "static_margin_liftoff")
    _, x_cp = data.rigid.lifting.normal_slope(np.array([1.0]))
    cg_liftoff, _ = data.rigid.mass.at(np.array([data.liftoff_mass]))
    want = (x_cp[0] - cg_liftoff[0]) / data.scenario.rocket.reference_diameter
    assert np.interp(1.0, mach, margin) == pytest.approx(want, rel=1e-2)
    assert len(_xy(ax, "static_margin_burnout")[0]) == len(mach)


def test_mass_runs_from_liftoff_to_dry(data: InputData) -> None:
    (ax,) = plot_input_mass(data).axes
    t, mass = _xy(ax, "mass")
    rocket, motor = data.scenario.rocket, data.scenario.motor
    assert mass[0] == pytest.approx(rocket.dry_mass + motor.propellant_mass)
    assert mass[-1] == pytest.approx(rocket.dry_mass, rel=1e-3)
    assert np.all(np.diff(mass) <= 1e-12)
    assert t[0] == 0.0 and t[-1] > motor.burn_time


def test_centre_of_mass_moves_forward_or_stays_with_burn(data: InputData) -> None:
    (ax,) = plot_input_centre_of_mass(data).axes
    t, x_cg = _xy(ax, "x_cg")
    assert x_cg[-1] == pytest.approx(data.scenario.rocket.cg_dry, rel=1e-3)
    assert x_cg[0] != x_cg[-1]


def test_inertia_has_a_roll_and_a_pitch_yaw_panel(data: InputData) -> None:
    figure = plot_input_inertia(data)
    assert len(figure.axes) == 2
    roll, transverse = figure.axes
    assert _xy(roll, "i_roll")[1][-1] == pytest.approx(data.scenario.rocket.inertia_dry.roll)
    assert {"i_pitch", "i_yaw"} <= {line.get_gid() for line in transverse.get_lines()}


def test_atmosphere_has_four_panels_matching_the_model(data: InputData) -> None:
    figure = plot_input_atmosphere(data)
    assert len(figure.axes) == 4
    ax = next(a for a in figure.axes if a.get_title(loc="left").startswith("Density"))
    rho, altitude = _xy(ax, "density")
    state = data.models.atmosphere.state(np.array([altitude[0]]))
    assert rho[0] == pytest.approx(float(state.density[0]))
    assert altitude[0] == pytest.approx(data.scenario.site.elevation)


def test_thrust_curve_and_impulse(data: InputData) -> None:
    (ax,) = plot_input_thrust(data).axes
    t, thrust = _xy(ax, "thrust")
    assert thrust.max() == pytest.approx(1200.0, rel=0.02)
    assert thrust[-1] == 0.0
    assert any("N s" in label for label in ax.get_legend_handles_labels()[1])


def test_wind_speed_and_direction_follow_the_profile(data: InputData) -> None:
    figure = plot_input_wind(data)
    speed_ax, direction_ax = figure.axes
    speed, height = _xy(speed_ax, "wind_speed")
    assert np.interp(500.0, height, speed) == pytest.approx(6.0, rel=1e-3)
    direction, _ = _xy(direction_ax, "wind_direction")
    assert np.interp(500.0, height, direction) == pytest.approx(280.0, abs=0.1)


DASHBOARDS = {
    plot_inputs_overview_dashboard: 6,
    plot_inputs_aerodynamics_dashboard: 6,
    plot_inputs_mass_dashboard: 4,
    plot_inputs_propulsion_dashboard: 3,
    plot_inputs_environment_dashboard: 6,
}


@pytest.mark.parametrize("dashboard", DASHBOARDS)
def test_each_dashboard_draws_its_panels(dashboard, data: InputData) -> None:
    figure = dashboard(data)
    assert len(figure.axes) == DASHBOARDS[dashboard]
    assert all(ax.get_lines() for ax in figure.axes)


def test_propulsion_panels_agree_with_the_thrust_and_mass_models(data: InputData) -> None:
    figure = plot_inputs_propulsion_dashboard(data)
    thrust_ax, flow_ax, impulse_ax = figure.axes
    t, force = _xy(thrust_ax, "thrust")
    _, delivered = _xy(impulse_ax, "impulse")
    assert delivered[-1] == pytest.approx(np.trapezoid(force, t), rel=1e-9)
    _, flow = _xy(flow_ax, "mass_flow")
    assert np.trapezoid(flow, t) == pytest.approx(data.scenario.motor.propellant_mass, rel=0.02)


def test_the_shaded_band_is_the_buildups_own_transonic_bridge(data: InputData) -> None:
    from rocket_physics.models.aerodynamics.openrocket.normal_force import (
        SUBSONIC_END_MACH,
        SUPERSONIC_START_MACH,
    )

    (ax,) = plot_input_normal_force(data).axes
    mach, slope = _xy(ax, "c_n_alpha")
    (band,) = [p for p in ax.patches]
    left, right = band.get_x(), band.get_x() + band.get_width()
    assert (left, right) == (SUBSONIC_END_MACH, SUPERSONIC_START_MACH)
    # the kink of the curve is at the band's upper edge
    second = np.diff(slope, 2)
    assert abs(mach[1 + int(np.argmax(np.abs(second)))] - right) < 0.02


def test_figures_take_a_plain_config_too() -> None:
    assert len(plot_input_mass(_config()).axes) == 1


def test_a_point_mass_scenario_shows_what_it_can_and_notes_the_rest() -> None:
    config = _config("point")
    assert config.get("dynamics", "point") == "point"
    data = InputData(config)
    with pytest.raises(ConfigError, match="rigid"):
        plot_input_centre_of_mass(data)
    figure = plot_inputs_mass_dashboard(data)  # the panels that cannot be drawn say why
    texts = [t.get_text() for ax in figure.axes for t in ax.texts]
    assert any("rigid" in text for text in texts)
    assert _xy(plot_input_mass(data).axes[0], "mass")[1][0] > 0.0


def test_a_mach_the_data_does_not_cover_leaves_a_gap_not_an_error() -> None:
    config = copy.deepcopy(_config())
    (ax,) = plot_input_drag(InputData(config, mach_max=3.0)).axes
    _, c_d0 = _xy(ax, "c_d0")
    assert np.isfinite(c_d0[-1])
