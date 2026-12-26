"""The avionics loop inside a flight (architecture-dof-ekf §9, DE-E4): sensors at their own rates,
the EKF started on the pad, a consumer that reads the estimate, the logs, for the point mass,
planar and 6DOF flights."""

from __future__ import annotations

import tomllib
import warnings
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from rocket_physics.actuators.interface import Loads
from rocket_physics.config.scenario import Scenario
from rocket_physics.errors import ConfigError
from rocket_physics.estimation.ekf import ErrorStateEkf, NavEstimate, ReplayBufferError
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight_from_scenario
from rocket_physics.simulations.monte_carlo import run_monte_carlo
from rocket_physics.types.results import SimulationResult

DEMO = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"

#: TEST-ONLY numbers: a stiff, well-damped, stable rocket (CP 0.4 m behind the CG).
TEST_RIGID_BODY = {
    "c_mq": -25.0,
    "c_lp": -0.5,
    "normal_force": "table",
    "normal_force_table": {"mach": [0.0, 3.0], "c_n_alpha": [12.0] * 2, "x_cp": [1.0] * 2},
}
RAIL_AZIMUTH = 90.0
FIELD = {"total_uT": 50.0, "inclination_deg": 60.0, "declination_deg": 5.0}


def sensors(noisy: bool, *, gps_latency: float = 0.05, **extra: Any) -> dict[str, Any]:
    """A full `[avionics]` block (TEST-ONLY numbers; an invented IMU of a plausible size)."""
    inertial = {"sample_rate_hz": 100.0, "noise_enabled": noisy}
    return {
        "pad_readings": 100,
        "imu": {
            "station": 0.5,
            "accelerometer": {**inertial, "noise_density": 1.5e-3, "bias_std": 0.02},
            "gyro": {**inertial, "noise_density": 1.5e-4, "bias_std": 0.001},
        },
        "barometer": {"sample_rate_hz": 50.0, "noise_enabled": noisy, "noise_std": 2.0},
        "gps": {
            "sample_rate_hz": 10.0,
            "noise_enabled": noisy,
            "latency": gps_latency,
            "sigma_horizontal": 1.5,
            "sigma_vertical": 3.0,
            "sigma_velocity": 0.1,
            "antenna": {"station": 0.3},
        },
        "magnetometer": {
            "sample_rate_hz": 20.0,
            "noise_enabled": noisy,
            "noise_std": 0.5,
            "field": FIELD,
        },
        **extra,
    }


def scenario_data(dynamics: str, avionics: dict[str, Any] | None = None) -> dict[str, Any]:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["dynamics"] = dynamics
    data["environment"]["atmosphere"] = {"name": "isa"}
    data["rocket"]["rigid_body"] = dict(TEST_RIGID_BODY)
    data["motor"]["propellant_inertia"] = {"roll": 0.0004, "pitch": 0.02}
    data["integration"] = {"max_step": 0.01}
    if avionics is not None:
        data["avionics"] = avionics
    return data


def _registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


def fly(data: dict[str, Any], duration: float = 8.0, **kwargs: Any) -> SimulationResult:
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        return run_flight_from_scenario(
            Scenario.validate(data), _registry(), flight_duration_s=duration, **kwargs
        )


@pytest.fixture(scope="module", params=["point", "planar", "6dof"])
def ideal(request: pytest.FixtureRequest) -> SimulationResult:
    """Ideal sensors, every model: the estimate must follow the truth."""
    return fly(scenario_data(request.param, sensors(False)))


# -- the filter against the truth ----------------------------------------------------------------


def test_with_ideal_sensors_the_filter_follows_the_truth_closely(ideal: SimulationResult) -> None:
    log = ideal.sensor_log
    assert log is not None
    t, truth, estimate = log.ekf.time, log.ekf.truth, log.ekf.measured
    assert t[0] == 0.0 and t.size > 500
    flying = t > 1.0
    position_error = np.linalg.norm(estimate[:, 0:3] - truth[:, 0:3], axis=1)[flying]
    velocity_error = np.linalg.norm(estimate[:, 3:6] - truth[:, 3:6], axis=1)[flying]
    attitude_error = np.degrees(
        2.0 * np.arccos(np.clip(np.abs(np.sum(estimate[:, 6:] * truth[:, 6:], axis=1)), 0.0, 1.0))
    )[flying]
    assert position_error.max() < 1.0
    assert velocity_error.max() < 0.5
    assert attitude_error.max() < 1.5


def test_ideal_sensors_are_never_rejected_and_liftoff_is_detected(ideal: SimulationResult) -> None:
    log = ideal.sensor_log
    assert log is not None
    # the gate may refuse the zero-velocity updates of the first samples of the thrust, while the
    # rocket already moves and the specific force is still below the liftoff threshold
    assert {k: v for k, v in log.rejected.items() if k != "zupt"} == {
        "baro": 0,
        "gps_position": 0,
        "gps_velocity": 0,
        "mag": 0,
    }
    assert log.skipped == {"invalid": 0, "replay_buffer": 0}
    assert log.liftoff_time is not None and 0.0 < log.liftoff_time < 0.5


# -- rates, logs ---------------------------------------------------------------------------------


def test_each_sensor_is_sampled_at_its_own_rate(ideal: SimulationResult) -> None:
    log = ideal.sensor_log
    assert log is not None
    end = ideal.trajectory.t[-1]
    for name, rate in (
        ("accelerometer", 100.0),
        ("gyro", 100.0),
        ("barometer", 50.0),
        ("gps", 10.0),
        ("magnetometer", 20.0),
    ):
        series = log.series[name]
        assert series.time[0] == 0.0
        np.testing.assert_allclose(np.diff(series.time), 1.0 / rate, atol=1e-9)
        late = 0.05 if name == "gps" else 0.0  # the last fixes were still on their way
        assert abs(series.time[-1] - end) <= 1.0 / rate + late + 1e-9, name


def test_the_estimate_is_logged_with_the_trajectory(ideal: SimulationResult) -> None:
    aux = ideal.trajectory.aux
    k = ideal.trajectory.t.size
    for name in ("est_position_d", "est_velocity_n", "est_q_0", "est_position_std_n", "est_roll"):
        assert aux[name].shape == (1, k), name
    assert aux["nis_gps_position"].shape == (1, k)
    # the height estimate follows the true height of the IMU point to within a metre or so
    height = -ideal.trajectory.position_site[0, :, 2]
    assert abs(float(np.max(-aux["est_position_d"][0])) - float(np.max(height))) < 2.0


# -- noise ---------------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def noisy() -> SimulationResult:
    return fly(scenario_data("planar", sensors(True)))


def test_noisy_readings_differ_from_the_truth_and_the_estimate_stays_consistent(
    noisy: SimulationResult,
) -> None:
    log = noisy.sensor_log
    assert log is not None
    accel = log.series["accelerometer"]
    assert np.std(accel.measured - accel.truth) > 0.0
    error = log.ekf.measured[:, 0:6] - log.ekf.truth[:, 0:6]
    sigma = log.ekf_sigma[:, 0:6]
    flying = log.ekf.time > 1.0
    # NEES of position and of velocity (3 dof each): about 3 when the covariance is honest. The
    # bounds are wide (the filter does not model scale factor or misalignment, and the early
    # climb is the least linear); the consistency study (DE-E5) tightens them.
    nees = np.sum((error / sigma) ** 2, axis=1)
    assert 0.3 < np.mean(nees[flying]) < 30.0
    assert np.linalg.norm(error[flying, 0:3], axis=1).max() < 5.0


def test_the_same_seed_gives_the_same_readings_and_another_seed_does_not() -> None:
    data = scenario_data("point", sensors(True))
    first, again = fly(data, 4.0), fly(data, 4.0)
    other = fly({**data, "seed": 43}, 4.0)
    assert first.sensor_log is not None and again.sensor_log is not None
    assert other.sensor_log is not None
    a, b, c = (r.sensor_log.series["accelerometer"].measured for r in (first, again, other))  # type: ignore[union-attr]
    np.testing.assert_array_equal(a, b)
    assert not np.array_equal(a, c)


# -- GPS delay -----------------------------------------------------------------------------------


def test_a_late_gps_fix_is_replayed_and_beats_using_it_as_if_current() -> None:
    def tail_error(replay: bool) -> float:
        extra = {"ekf": {"replay_gps": replay}}
        data = scenario_data("planar", sensors(False, gps_latency=0.15, **extra))
        del data["avionics"]["barometer"]  # no other height source: GPS alone fixes position
        result = fly(data, 6.0)
        log = result.sensor_log
        assert log is not None
        mask = log.ekf.time > 2.5
        return float(
            np.linalg.norm(log.ekf.measured[mask, 0:3] - log.ekf.truth[mask, 0:3], axis=1).mean()
        )

    assert tail_error(True) < 0.5 * tail_error(False)


def test_a_fix_the_buffer_cannot_replay_is_skipped_and_counted_never_fatal(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    data = scenario_data("point", sensors(False, gps_latency=0.2))
    normal = fly(data, 3.0)
    assert normal.sensor_log is not None and normal.sensor_log.skipped["replay_buffer"] == 0

    def refuse(self: ErrorStateEkf, *args: Any, **kwargs: Any) -> tuple[bool, bool]:
        raise ReplayBufferError("older than the buffer")

    monkeypatch.setattr(ErrorStateEkf, "update_gps_delayed", refuse)
    result = fly(data, 3.0)
    assert result.sensor_log is not None
    assert result.sensor_log.skipped["replay_buffer"] == result.sensor_log.series["gps"].time.size


def test_the_example_toml_block_runs_in_every_model_with_a_baro_bias_state_and_a_consumer() -> None:
    block = tomllib.loads((DEMO.parent / "avionics_block.toml").read_text(encoding="utf-8"))
    for dynamics in ("point", "planar", "6dof"):
        data = scenario_data(dynamics)
        data["avionics"] = block["avionics"]
        seen: list[float] = []
        result = fly(data, 3.0, consumer=lambda estimate: seen.append(estimate.height))
        log = result.sensor_log
        assert log is not None and log.ekf_sigma.shape[1] == 16  # the barometer bias is a state
        assert seen, dynamics
        error = log.ekf.measured[:, 0:3] - log.ekf.truth[:, 0:3]
        assert np.linalg.norm(error, axis=1)[log.ekf.time > 1.0].max() < 8.0, dynamics


# -- CSV -----------------------------------------------------------------------------------------


def test_the_estimate_and_the_sensor_log_export_as_csv(tmp_path: Path) -> None:
    from rocket_physics.presentation import flight_columns, sensor_tables, write_sensor_csvs

    result = fly(scenario_data("point", sensors(True)), 3.0)
    columns = flight_columns(result)
    assert "est_position_d [m]" in columns and "nis_baro" in columns
    tables = sensor_tables(result)
    assert set(tables) == {"accelerometer", "gyro", "barometer", "gps", "magnetometer", "ekf"}
    assert "sigma_position_n" in tables["ekf"] and "p_n_estimate" in tables["ekf"]
    paths = write_sensor_csvs(result, tmp_path / "sensors")
    assert len(paths) == 6 and all(p.stat().st_size > 0 for p in paths)
    with pytest.raises(ConfigError, match="overwrite"):
        write_sensor_csvs(result, tmp_path / "sensors")
    with pytest.raises(ConfigError, match="no sensor log"):
        sensor_tables(fly(scenario_data("point"), 1.0))


# -- the consumer --------------------------------------------------------------------------------


class RecordingActuator:
    makes_moment = False
    max_step = None

    def __init__(self) -> None:
        self.commands: list[tuple[float, Any]] = []

    def command(self, t: float, value: Any) -> None:
        self.commands.append((t, value))

    def reset(self) -> None:
        self.commands.clear()

    def initial_state(self, vehicle: Any) -> np.ndarray:
        return np.zeros((*np.shape(vehicle.velocity_air)[:-1], 0))

    def state_rate(self, vehicle: Any, state: np.ndarray) -> np.ndarray:
        return np.zeros_like(state)

    def loads(self, vehicle: Any, state: np.ndarray) -> Loads:
        zero = np.zeros(np.shape(vehicle.velocity_air))
        return Loads(force=zero, moment=zero.copy())


def test_the_consumer_reads_the_estimate_and_its_command_arrives_after_the_latency() -> None:
    seen: list[NavEstimate] = []

    def consumer(estimate: NavEstimate) -> float | None:
        seen.append(estimate)
        return None if estimate.time < 1.0 else estimate.height

    actuator = RecordingActuator()
    data = scenario_data(
        "6dof", sensors(False, consumer_rate_hz=10.0, consumer_latency=0.03, consumer_start=0.5)
    )
    fly(data, 4.0, consumer=consumer, actuator=actuator)
    assert [e.time for e in seen[:3]] == pytest.approx([0.5, 0.6, 0.7], abs=0.011)
    assert actuator.commands, "the actuator was never commanded"
    first_time, first_value = actuator.commands[0]
    assert first_time == pytest.approx(1.03, abs=1e-6)  # the first start with a command is at 1.0 s
    assert first_value > 0.0
    assert all(isinstance(e, NavEstimate) for e in seen)


def test_a_consumer_without_an_avionics_block_is_refused() -> None:
    with pytest.raises(ConfigError, match="avionics"):
        fly(scenario_data("point"), 1.0, consumer=lambda estimate: 0.0)


def test_avionics_and_a_control_law_cannot_both_run() -> None:
    data = scenario_data("point", sensors(False))
    data["control"] = {"law": "airbrake-fixed", "sample_rate_hz": 10.0, "gains": {"extension": 0.5}}
    data["airbrake"] = {
        "max_rate": 2.0,
        "drag": {"name": "linearized", "params": {"mach": [0.0, 0.9], "slope": [0.35, 0.55]}},
    }
    with pytest.raises(ConfigError, match="cannot both run"):
        Scenario.validate(data)


# -- switched off, configuration -----------------------------------------------------------------


def test_a_flight_without_avionics_has_no_sensor_log_and_no_estimate_columns() -> None:
    result = fly(scenario_data("point"), 4.0)
    assert result.sensor_log is None
    assert not any(name.startswith("est_") for name in result.trajectory.aux)
    assert "sensor_log" not in result.to_dict()


def test_avionics_does_not_change_the_flight() -> None:
    # the loop only reads the flight; its extra step-grid points and a zero force are all it adds
    plain = fly(scenario_data("planar"), 6.0)
    with_avionics = fly(scenario_data("planar", sensors(True)), 6.0)
    np.testing.assert_allclose(plain.trajectory.y, with_avionics.trajectory.y, rtol=1e-9, atol=1e-9)


def test_the_barometer_bias_is_estimated_when_a_barometer_is_fitted_unless_switched_off() -> None:
    """The pad pressure the heights are measured from is itself a noisy mean: one constant bias,
    so the default carries the 16th state whenever there is a barometer."""
    sigma = lambda block: fly(scenario_data("point", block), 1.0).sensor_log.ekf_sigma.shape[1]  # noqa: E731
    assert sigma(sensors(False)) == 16
    off = sensors(False)
    off["ekf"] = {"baro_bias_state": False}
    assert sigma(off) == 15
    no_baro = sensors(False)
    del no_baro["barometer"]
    assert sigma(no_baro) == 15


def test_an_imu_is_required() -> None:
    data = scenario_data("point", {"barometer": {"sample_rate_hz": 10.0}, "pad_roll_deg": 0.0})
    with pytest.raises(ConfigError, match="IMU"):
        fly(data, 1.0)


def test_the_alignment_needs_a_magnetometer_or_a_pad_roll() -> None:
    block = sensors(False)
    del block["magnetometer"]
    with pytest.raises(ConfigError, match="pad_roll_deg"):
        fly(scenario_data("point", block), 1.0)


def test_without_a_magnetometer_the_pad_roll_aligns_the_filter() -> None:
    block = sensors(False, pad_roll_deg=RAIL_AZIMUTH + 90.0)
    del block["magnetometer"]
    result = fly(scenario_data("point", block), 4.0)
    log = result.sensor_log
    assert log is not None and "magnetometer" not in log.series
    error = log.ekf.measured[:, 0:3] - log.ekf.truth[:, 0:3]
    assert np.linalg.norm(error, axis=1).max() < 1.5


def test_the_sensor_parameters_can_be_dispersed_in_a_monte_carlo_study() -> None:
    data = scenario_data("point", sensors(True))
    data["integration"]["duration"] = 3.0
    data["dispersion"] = {
        "fields": {
            "avionics.gps.sigma_horizontal": {"normal": [1.5, 0.3]},
            "avionics.imu.accelerometer.bias_std": {"scale_normal": [0.2]},
        }
    }
    study = run_monte_carlo(Scenario.validate(data), _registry(), samples=2)
    assert not study.failed
    assert set(study.inputs) == set(data["dispersion"]["fields"])
    assert np.all(np.isfinite(study.inputs["avionics.gps.sigma_horizontal"]))


def test_each_sensor_has_its_own_reproducible_stream() -> None:
    # changing the GPS block leaves the readings of every other sensor as they were
    base = fly(scenario_data("point", sensors(True)), 3.0)
    other = scenario_data("point", sensors(True))
    other["avionics"]["gps"]["sigma_horizontal"] = 5.0
    changed = fly(other, 3.0)
    assert base.sensor_log is not None and changed.sensor_log is not None
    for name in ("accelerometer", "gyro", "barometer", "magnetometer"):
        np.testing.assert_array_equal(
            base.sensor_log.series[name].measured, changed.sensor_log.series[name].measured
        )
    assert not np.array_equal(
        base.sensor_log.series["gps"].measured, changed.sensor_log.series["gps"].measured
    )


def test_the_point_mass_imu_truth_has_the_angular_acceleration_its_velocity_needs(
    ideal: SimulationResult,
) -> None:
    """The point mass turns its axis with the air-relative velocity (fast near apogee); the IMU
    truth must carry `alpha x r` or the velocity of the IMU point and its integrated specific
    force part ways by `Delta omega x r` (DE-E5: it was a 0.2 m/s error after apogee)."""
    log = ideal.sensor_log
    assert log is not None
    near_apogee = (log.ekf.time > 3.0) & (log.ekf.time < 7.0)
    velocity_error = np.linalg.norm(log.ekf.measured[:, 3:6] - log.ekf.truth[:, 3:6], axis=1)
    assert velocity_error[near_apogee].max() < 0.05
