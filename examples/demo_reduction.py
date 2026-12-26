"""Demo: reduce a 6DOF state to a planar start and predict the apogee with the planar model.

    python examples/demo_reduction.py

This is what an air-brake controller does at every control step: take the current (estimated)
6DOF state, `reduce()` it to the vertical plane of the air-relative velocity, fly the planar model
forward to the apogee, and read the predicted apogee. Here the "control step" is burnout:

  1. fly the 6DOF rocket (crosswind, wind shear) up to burnout;
  2. `reduce(state, wind, "air-relative")` -> `PlanarStart` (state in the plane + `ReductionReport`
     saying what was dropped: the sideslip, the crosswind, the yaw rate, ...);
  3. fly the planar model from there with `stop_at="apogee"`;
  4. compare with the apogee of the full 6DOF flight.

Every physical number lives in `demo_6dof.toml` and is a PLACEHOLDER: replace it with your rocket's
data. No controller logic here; the point is the calling pattern.
"""

from __future__ import annotations

import tomllib
import warnings
from pathlib import Path
from typing import Any

import numpy as np

from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.numerics.grid import make_step_grid
from rocket_physics.simulations.flight import run_flight, run_flight_from_scenario
from rocket_physics.simulations.reduction import PlanarStart, reduce
from rocket_physics.simulations.scenario_models import (
    resolve_scenario_models,
    rigid_body_from_scenario,
)
from rocket_physics.types.frames import LaunchFrame

SCENARIO = Path(__file__).with_name("demo_6dof.toml")


def main(compare: bool = True, horizon: float = 60.0) -> dict[str, Any]:
    """Run the three steps above; print the report and the apogees; return them for a test."""
    scenario = Scenario.model_validate(tomllib.loads(SCENARIO.read_text(encoding="utf-8")))
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    models = resolve_scenario_models(scenario, registry)
    site = scenario.site
    frame = LaunchFrame(earth="flat", latitude=site.latitude, elevation=site.elevation)
    rail = np.tile(rail_direction_ned(site.rail_elevation, site.rail_azimuth), (1, 1))

    # 1. the 6DOF flight to burnout (a rocket on the rail warns about nothing here; flow from
    #    behind after apogee would, which is not reached).
    burnout = scenario.motor.burn_time
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        up_to_burnout = run_flight_from_scenario(scenario, registry, flight_duration_s=burnout)
    t_now = float(up_to_burnout.trajectory.t[-1])
    state = up_to_burnout.trajectory.y[0, -1, :14]  # pos, vel, mass, quat, body rates

    # 2. the reduction. The wind the controller believes in, as a function of altitude: here the
    #    scenario's own wind model at the horizontal position of the rocket.
    h_now = float(frame.altitude(state[np.newaxis, 0:3])[0])

    def wind_hint(altitude: float) -> np.ndarray:
        pos = state[0:3].copy()
        pos[2] -= altitude - h_now  # same place, another height
        return np.asarray(models.air_velocity(t_now, pos[np.newaxis]), dtype=float).reshape(3)

    start = reduce(
        state,
        wind_hint,
        "air-relative",
        t=t_now,
        frame=frame,
        rail_azimuth_deg=site.rail_azimuth,
    )
    report = start.report
    print(f"REDUCTION at t = {t_now:.2f} s (method: {report.method})")
    print(f"  plane azimuth                  {np.degrees(report.plane_azimuth):8.1f} deg")
    print(f"  crosswind dropped              {report.crosswind_dropped:8.2f} m/s")
    print(f"  ground velocity dropped        {report.ground_velocity_dropped:8.2f} m/s")
    print(f"  air-relative velocity dropped  {report.air_velocity_dropped:8.2f} m/s  (0 = exact)")
    print(f"  sideslip dropped               {np.degrees(report.sideslip_dropped):8.2f} deg")
    print(f"  attitude dropped               {np.degrees(report.attitude_dropped):8.2f} deg")
    print(f"  yaw rate dropped               {np.degrees(report.yaw_rate_dropped):8.2f} deg/s")
    print(
        f"  airspeed / planar airspeed     {report.airspeed:8.2f} / "
        f"{report.airspeed_planar:.2f} m/s"
    )
    if report.shear_bound is not None:
        print(f"  wind-shear error bound (eps_D) {report.shear_bound:8.3f}")

    # 3. the planar flight to apogee
    predicted = _planar_apogee(scenario, models, start, frame, rail, horizon)
    out: dict[str, Any] = {"predicted_apogee": predicted, "report": report}
    print(f"\nPredicted apogee (planar, from burnout): {predicted:.1f} m (above sea level)")

    # 4. the truth
    if compare:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            full = run_flight_from_scenario(scenario, registry, flight_duration_s=horizon / 2)
        truth = float(full.metrics["apogee"])
        out["true_apogee"] = truth
        print(f"Apogee of the full 6DOF flight:           {truth:.1f} m (above sea level)")
        print(f"Prediction error:                         {predicted - truth:+.1f} m")
    return out


def _planar_apogee(
    scenario: Scenario,
    models: Any,
    start: PlanarStart,
    frame: LaunchFrame,
    rail: np.ndarray,
    horizon: float,
) -> float:
    rigid = rigid_body_from_scenario(scenario, models)
    grid = make_step_grid(start.t0, start.t0 + horizon, max_step=scenario.integration.max_step)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        result = run_flight(
            frame,
            start.y0,
            grid,
            rail_direction=rail,
            rail_length=None,  # already in the air
            gravity=models.gravity,
            thrust=models.thrust,
            drag=models.drag,
            mass_flow_rate=models.mass_flow_rate,
            air_velocity=start.air_velocity(frame),
            atmosphere=models.atmosphere,
            thrust_at_altitude=models.thrust_at_altitude,
            drag_in_air=models.body.drag_in_air,
            burnout_time=scenario.motor.burn_time,
            dynamics=start.dynamics(rigid),
            stop_at="apogee",
        )
    return float(result.metrics["apogee"])


if __name__ == "__main__":
    main()
