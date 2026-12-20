"""A rigid body turning under an actuator, with no translation (standalone: the flight of the point
mass has no attitude).

The state is `[q, omega, actuator state]`. The actuator is any `Actuator` with a moment; its command
is set once per grid point from the rate the controller sees, then held over the step. That rate is
`gyro.measure(omega)`, or the truth if there is no gyro, so the controller never sees the true state
when a gyro is given. The quaternion is normalised after each step.

    controller = lambda t, rate: -k * rate        # damp the spin (a wanted torque for wheels)

Docs: dev/docs/latex/models/actuation.tex.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from rocket_physics.actuators.interface import Actuator, VehicleState, reset_actuator
from rocket_physics.dynamics.rotational import rigid_body_rates
from rocket_physics.errors import ConfigError
from rocket_physics.models.protocols import SensorModel
from rocket_physics.numerics.rk4 import FixedStepRK4


@dataclass(frozen=True)
class RotationResult:
    t: np.ndarray  # (K,)
    attitude: np.ndarray  # (K, 4), q rocket -> NED, scalar first
    rate: np.ndarray  # (K, 3), omega in rocket axes
    state: np.ndarray  # (K, m), the actuator state (wheel momentum h)


def _vehicle(t: float, q: np.ndarray, omega: np.ndarray) -> VehicleState:
    """A body that only turns: no air, no velocity."""
    zero = np.array(0.0)
    return VehicleState(t, np.zeros(3), np.array(1.0), zero, zero, zero, attitude=q, rate=omega)


def run_rotation(
    inertia: np.ndarray,
    actuator: Actuator,
    t_grid: np.ndarray,
    controller: Callable[[float, np.ndarray], object] | None = None,
    *,
    attitude0: np.ndarray,
    rate0: np.ndarray,
    gyro: SensorModel | None = None,
    external_torque: Callable[[float], np.ndarray] | None = None,
) -> RotationResult:
    """`inertia` is the `(3, 3)` inertia of the body in rocket axes, `external_torque(t)` a moment
    in rocket axes.

    With reaction wheels, `inertia` must be the body inertia WITHOUT the wheels' own spin inertia,
    `actuator.body_inertia(cad_inertia)`; the CAD value (wheels locked) counts that inertia twice
    and the run is wrong without a word.

    `controller(t, rate)` sees the body rate (through `gyro` if given) and nothing else: no
    attitude and no wheel speeds. Pointing control or momentum dumping needs more than this run
    gives it. The actuator is reset first, so one actuator object serves any number of runs."""
    if np.max(np.diff(t_grid)) >= actuator.max_step:
        raise ConfigError(f"the step must be below {actuator.max_step} s for this actuator")
    reset_actuator(actuator)

    q0, omega0 = np.asarray(attitude0, dtype=float), np.asarray(rate0, dtype=float)
    state0 = actuator.initial_state(_vehicle(t_grid[0], q0, omega0))
    y = np.concatenate([q0, omega0, state0])

    def rhs(t: float, ys: np.ndarray) -> np.ndarray:
        q, omega, state = ys[0, :4], ys[0, 4:7], ys[0, 7:]
        vehicle = _vehicle(t, q, omega)
        moment = actuator.loads(vehicle, state).moment
        if external_torque is not None:
            moment = moment + external_torque(t)
        q_dot, omega_dot = rigid_body_rates(q, omega, moment, inertia)
        return np.concatenate([q_dot, omega_dot, actuator.state_rate(vehicle, state)])[None]

    history = np.empty((len(t_grid), len(y)))
    for k, t in enumerate(t_grid):
        omega = y[4:7]
        if controller is not None:
            actuator.command(t, controller(t, omega if gyro is None else gyro.measure(omega)))
        history[k] = y
        if k + 1 < len(t_grid):
            step = FixedStepRK4().integrate(rhs, y[None], t_grid[k : k + 2])
            y = step.y[0, 1]
            y[:4] /= np.linalg.norm(y[:4])

    return RotationResult(
        np.asarray(t_grid, dtype=float), history[:, :4], history[:, 4:7], history[:, 7:]
    )
