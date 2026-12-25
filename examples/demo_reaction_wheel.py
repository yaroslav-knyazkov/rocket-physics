"""Reaction wheels: one wheel stops a spin, then four pyramid wheels damp a tumble.

No external torque, so the total momentum in the ground frame must stay put: the wheels only take
it from the body. Run: python examples/demo_reaction_wheel.py
"""

import numpy as np

from rocket_physics.actuators.reaction_wheels import ReactionWheels
from rocket_physics.models.actuation.reaction_wheel import Wheel
from rocket_physics.simulations.rotation import run_rotation

CAD_INERTIA = np.diag([0.5, 0.8, 0.8])  # the vehicle with the wheels locked
IDENTITY = np.array([1.0, 0.0, 0.0, 0.0])


def damp(gain: float):
    """The controller: ask for a torque against the measured rate."""
    return lambda t, rate: -gain * rate


def main() -> None:
    one = ReactionWheels([Wheel(inertia=0.002, max_torque=0.05, max_speed=600.0)])
    body = one.body_inertia(CAD_INERTIA)
    t = np.arange(0.0, 30.0, 0.05)
    run = run_rotation(body, one, t, damp(0.5), attitude0=IDENTITY, rate0=np.array([1.0, 0, 0]))
    print("one wheel on x, body spinning at 1 rad/s")
    for k in range(0, len(t), 100):
        speed = run.state[k, 0] / 0.002 - run.rate[k, 0]
        print(f"  t={t[k]:4.1f} s  body rate {run.rate[k, 0]:6.3f} rad/s  wheel {speed:6.1f} rad/s")

    # four wheels on a cone, 35 degrees off the x axis
    tilt = np.radians(35.0)
    axes = [
        (np.cos(tilt), np.sin(tilt) * np.cos(a), np.sin(tilt) * np.sin(a))
        for a in np.arange(4) * np.pi / 2
    ]
    four = ReactionWheels([Wheel(0.002, 0.05, 600.0, axis=axis) for axis in axes])
    body = four.body_inertia(CAD_INERTIA)
    q0 = np.array([0.8, 0.2, -0.4, 0.4])
    q0 /= np.linalg.norm(q0)
    run = run_rotation(body, four, t, damp(0.5), attitude0=q0, rate0=np.array([0.6, -0.4, 0.5]))
    momentum = np.array(
        [four.momentum_ned(q, w, h, body) for q, w, h in zip(run.attitude, run.rate, run.state)]
    )
    drift = np.linalg.norm(momentum - momentum[0], axis=1).max() / np.linalg.norm(momentum[0])
    print("four pyramid wheels, tumbling body")
    print(f"  rate {np.linalg.norm(run.rate[0]):.3f} -> {np.linalg.norm(run.rate[-1]):.4f} rad/s")
    speeds = four.wheel_speed(run.rate[-1], run.state[-1])
    print(f"  wheel speeds at the end (rad/s): {np.round(speeds, 1)}")
    print(f"  momentum check: largest change of the total momentum, relative {drift:.1e}")


if __name__ == "__main__":
    main()
