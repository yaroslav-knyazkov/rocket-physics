"""Height and speed of a rising rocket from a noisy barometer and a noisy accelerometer.

Truth: a made-up flight from the pad, 4 s at +40 m/s^2, then a coast at -12 m/s^2.
The barometer reads static pressure (Pa), the accelerometer the vertical specific force.
Run: python examples/demo_kalman.py
"""

import numpy as np

from rocket_physics.config.sensors import SensorSpec
from rocket_physics.estimation.pressure_height import height_std, isa_height
from rocket_physics.estimation.vertical import VerticalFilter
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.sensors.noisy import NoisySensor, sensor_rng

G, DT, STEPS = 9.80665, 0.05, 300


def main() -> None:
    atmosphere = Isa(IsaConfig())
    barometer = NoisySensor(SensorSpec(noise_std=30.0), sensor_rng(1, "barometer"))
    accelerometer = NoisySensor(SensorSpec(noise_std=0.3, bias=0.3), sensor_rng(1, "accel"))
    pad_pressure = float(atmosphere.state(np.array(0.0)).ambient_pressure)

    filt = VerticalFilter(acceleration_std=0.3, bias_std=0.5)
    raw_errors, filtered_errors = [], []
    height, speed = 0.0, 0.0
    print("   t     raw height error   filtered error   speed error   (m, m, m/s)")
    for k in range(1, STEPS + 1):
        t = k * DT
        a = 40.0 if t <= 4.0 else -12.0  # a burn, then a coast
        height, speed = height + speed * DT + a * DT**2 / 2, speed + a * DT
        pressure = float(barometer.measure(atmosphere.state(np.array(height)).ambient_pressure))
        raw_height = float(isa_height(pressure) - isa_height(pad_pressure))
        # on a vertical rail the accelerometer feels a + g along the axis; the filter wants a
        reading = float(accelerometer.measure(np.array(a + G)))

        filt.predict(reading - G, DT)
        filt.update_height(raw_height, height_std(pressure, 30.0))
        estimate = filt.estimate(t)

        raw_errors.append(raw_height - height)
        filtered_errors.append(estimate.height - height)
        if k % 50 == 0:
            print(
                f"{t:5.1f}  {raw_errors[-1]:15.2f}  {filtered_errors[-1]:15.2f}"
                f"  {estimate.speed - speed:12.2f}"
            )
    rms = lambda e: float(np.sqrt(np.mean(np.square(e))))  # noqa: E731
    print(f"RMS height error: raw {rms(raw_errors):.2f} m, filtered {rms(filtered_errors):.2f} m")
    print(f"accelerometer bias found: {filt.state.mean[2]:.2f} m/s^2 (true 0.30)")


if __name__ == "__main__":
    main()
