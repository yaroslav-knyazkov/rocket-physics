"""Demo: a flight with noisy sensors and an EKF; the estimate against the truth at apogee.

    python examples/demo_ekf.py

The `[avionics]` block (`demo_avionics.toml`) puts an IMU, a barometer, a GPS (with latency) and a
magnetometer in the rocket, each with its own rate and noise, and an error-state EKF fed by them.
The flight carries the filter's estimate in its output. Your controller is a `consumer`: a function
called with each `NavEstimate` (what the filter knows: position, velocity, attitude, rates,
covariance). Here the consumer only records the state an apogee predictor would start from; there
is no control law in this library's flight.

All sensor numbers are PLACEHOLDERS: replace them with your sensors' datasheets. The rocket
(`demo_6dof.toml`) is a placeholder too. The IMU sits 0.5 m aft of the nose, off the centre of
gravity: the filter tracks the IMU point, and `NavEstimate.position` is that point.
"""

from __future__ import annotations

import sys
import tomllib
import warnings
from pathlib import Path

import numpy as np

from rocket_physics.config.scenario import Scenario
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight_from_scenario

HERE = Path(__file__).parent


def main(duration: float = 25.0) -> dict[str, float]:
    """Fly `duration` s (apogee at about 19 s), print, return the errors at apogee."""
    data = tomllib.loads((HERE / "demo_6dof.toml").read_text(encoding="utf-8"))
    data |= tomllib.loads((HERE / "demo_avionics.toml").read_text(encoding="utf-8"))
    data["dynamics"] = "6dof"
    scenario = Scenario.model_validate(data)
    registry = ModelRegistry()
    register_builtin_adapters(registry)

    # The consumer: called at `consumer_rate_hz` with the filter's NavEstimate. It returns None
    # (no command). A controller would return its command here.
    record: list[tuple[float, float, float]] = []

    def consumer(estimate):  # type: ignore[no-untyped-def]
        record.append((estimate.time, estimate.height, estimate.vertical_speed))

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        result = run_flight_from_scenario(
            scenario, registry, flight_duration_s=duration, consumer=consumer
        )

    traj = result.trajectory
    t_apogee = float(result.metrics["apogee_time"])
    k = int(np.argmin(np.abs(traj.t - t_apogee)))
    true_height, true_climb = -float(traj.y[0, k, 2]), -float(traj.y[0, k, 5])
    times = np.array([r[0] for r in record])
    j = int(np.argmin(np.abs(times - t_apogee)))
    est_height, est_climb = record[j][1], record[j][2]

    print(f"At apogee (t = {t_apogee:.2f} s), the consumer's last estimate (t = {times[j]:.2f} s):")
    print(
        f"  height          truth {true_height:9.2f} m    estimate {est_height:9.2f} m"
        f"    error {est_height - true_height:+.2f} m"
    )
    print(
        f"  vertical speed  truth {true_climb:9.2f} m/s  estimate {est_climb:9.2f} m/s"
        f"  error {est_climb - true_climb:+.2f} m/s"
    )
    log = result.sensor_log
    assert log is not None
    print(f"\nconsumer calls: {len(record)}; liftoff detected at t = {log.liftoff_time}")
    print(f"updates rejected by the chi-square gate: {dict(log.rejected)}")
    print(f"GPS fixes skipped: {dict(log.skipped)}")
    return {"height_error": est_height - true_height, "climb_error": est_climb - true_climb}


if __name__ == "__main__":
    main(*(float(a) for a in sys.argv[1:2]))
