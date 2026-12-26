"""Rigid-body flights against closed-form solutions (architecture-dof-ekf §13.3). Planar 3DOF here;
the 6DOF rows join with that model. Every number is TEST-ONLY, chosen to make the closed form clean.

Axes: North, East, Down. The body flies North with its axis pitched up by `alpha_0`; the plane is
the North-Down plane, its normal East.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from flight_helpers import FlatGravity
from tolerances import ANALYTIC

from rocket_physics.dynamics.attitude import quat_from_matrix, rotation_matrix
from rocket_physics.dynamics.loads import BodyDragAxial, RigidBodyModels, ThrustGeometry
from rocket_physics.dynamics.models import Planar
from rocket_physics.models.aerodynamics.lifting import NormalForceTable, TableLiftingAero
from rocket_physics.models.atmosphere.constant import ConstantAtmosphere, ConstantAtmosphereConfig
from rocket_physics.models.mass.properties import (
    MassProperties,
    MassPropertiesConfig,
    PrincipalMoments,
)
from rocket_physics.simulations.flight import run_flight
from rocket_physics.types.frames import LaunchFrame

FRAME = LaunchFrame(earth="flat", latitude=39.0, elevation=0.0)
NORMAL = np.array([0.0, 1.0, 0.0])

DENSITY = 1.225
SPEED = 100.0
REFERENCE_AREA = 0.02
REFERENCE_DIAMETER = 0.16
I_PITCH = 1.0
C_N_ALPHA = 12.0
LEVER = 0.4  # x_cp - x_cg
X_CG = 1.0
HUGE_MASS = 1e9  # so that the normal force cannot change the speed or the flight path


def _rigid(*, c_n_alpha: float, c_mq: float, c_d: float) -> RigidBodyModels:
    mass = MassProperties(
        MassPropertiesConfig(
            dry_mass_kg=HUGE_MASS,
            dry_cg_m=X_CG,
            dry_inertia=PrincipalMoments(roll=0.01, pitch=I_PITCH, yaw=I_PITCH),
            propellant_mass_kg=1e-3,
            propellant_station_m=X_CG,  # on the CG: it does not move it
            propellant_inertia=PrincipalMoments(roll=1e-9, pitch=1e-9, yaw=1e-9),
        )
    )
    table = NormalForceTable(
        mach=(0.0, 3.0), c_n_alpha=(c_n_alpha, c_n_alpha), x_cp_m=(X_CG + LEVER, X_CG + LEVER)
    )
    return RigidBodyModels(
        mass=mass,
        lifting=TableLiftingAero(table),
        axial=BodyDragAxial(lambda mach: c_d * np.ones_like(mach)),
        reference_area=REFERENCE_AREA,
        reference_diameter=REFERENCE_DIAMETER,
        c_lp=0.0,
        c_mq=c_mq,
        thrust_geometry=ThrustGeometry(nozzle_station=2.0),
        mass_flow_rate=lambda t: 0.0,
        jet_damping=False,
    )


def _fly(rigid: RigidBodyModels, y0: np.ndarray, duration: float, step: float, **kwargs):  # type: ignore[no-untyped-def]
    return run_flight(
        FRAME,
        y0,
        np.arange(0.0, duration + 0.5 * step, step),
        rail_direction=np.array([[1.0, 0.0, 0.0]]),
        rail_length=None,
        gravity=kwargs.pop("gravity", FlatGravity(0.0)),
        thrust=lambda t: 0.0,
        drag=lambda t, h, v: 0.0,
        mass_flow_rate=lambda t: 0.0,
        atmosphere=ConstantAtmosphere(ConstantAtmosphereConfig(density_kg_m3=DENSITY)),
        dynamics=Planar(rigid, NORMAL),
        **kwargs,
    )


def _pitched_up_state(alpha_0: float, speed: float = SPEED) -> np.ndarray:
    """Flying North at `speed`, the axis pitched up by `alpha_0` (so the angle of attack is
    `alpha_0`), no body rate."""
    x_b = np.array([math.cos(alpha_0), 0.0, -math.sin(alpha_0)])
    axes = np.stack([x_b, NORMAL, np.cross(x_b, NORMAL)], axis=-1)
    y0 = np.zeros((1, 14))
    y0[0, 0:3] = (0.0, 0.0, -1000.0)
    y0[0, 3] = speed
    y0[0, 6] = HUGE_MASS
    y0[0, 7:11] = quat_from_matrix(axes)
    return y0


def _pitch_angle(y: np.ndarray) -> np.ndarray:
    """Elevation of the body axis above the horizon, `(K,)`."""
    x_b = rotation_matrix(y[0, :, 7:11])[:, :, 0]
    return np.arctan2(-x_b[:, 2], x_b[:, 0])


C_MQ = -200.0
ALPHA_0 = math.radians(2.0)
_Q_S = 0.5 * DENSITY * SPEED**2 * REFERENCE_AREA
#: The wind-tunnel oscillator `alpha'' + 2 sigma alpha' + w_n^2 alpha = 0`, with
#: `w_n^2 = q S C_Na l / I` and `sigma = zeta w_n = -q S d^2 C_mq / (4 V I)`.
OMEGA_N = math.sqrt(_Q_S * C_N_ALPHA * LEVER / I_PITCH)
SIGMA = -_Q_S * REFERENCE_DIAMETER**2 * C_MQ / (4.0 * SPEED * I_PITCH)
OMEGA_D = math.sqrt(OMEGA_N**2 - SIGMA**2)


@pytest.fixture(scope="module")
def wind_tunnel():  # type: ignore[no-untyped-def]
    """A rocket held at 100 m/s by a huge mass, released 2 degrees off the wind."""
    return _fly(
        _rigid(c_n_alpha=C_N_ALPHA, c_mq=C_MQ, c_d=0.3), _pitched_up_state(ALPHA_0), 1.2, 2e-3
    )


def test_pitch_oscillation_in_a_wind_tunnel_matches_the_damped_oscillator(wind_tunnel) -> None:  # type: ignore[no-untyped-def]
    t = wind_tunnel.trajectory.t
    expected = (
        ALPHA_0 * np.exp(-SIGMA * t) * (np.cos(OMEGA_D * t) + SIGMA / OMEGA_D * np.sin(OMEGA_D * t))
    )
    np.testing.assert_allclose(
        _pitch_angle(wind_tunnel.trajectory.y), expected, atol=1e-4 * ALPHA_0
    )
    # the speed was held by the large mass, so q and the flight path did not change
    np.testing.assert_allclose(wind_tunnel.trajectory.y[0, :, 3], SPEED, rtol=1e-6)


def test_pitch_frequency_and_decay_rate_agree_to_a_part_in_a_thousand(wind_tunnel) -> None:  # type: ignore[no-untyped-def]
    t, angle = wind_tunnel.trajectory.t, _pitch_angle(wind_tunnel.trajectory.y)

    # zero crossings (interpolated between samples) are half a damped period apart
    i = np.flatnonzero(np.sign(angle[:-1]) != np.sign(angle[1:]))
    crossings = t[i] + (t[i + 1] - t[i]) * angle[i] / (angle[i] - angle[i + 1])
    half_period = (crossings[-1] - crossings[0]) / (crossings.size - 1)
    assert math.pi / half_period == pytest.approx(OMEGA_D, rel=1e-3)

    # consecutive upward peaks, one damped period apart, shrink by exp(-sigma T_d) each
    # (each peak is refined by a parabola through its three samples)
    step = t[1] - t[0]
    peaks = [
        k for k in range(1, t.size - 1) if angle[k] > angle[k - 1] and angle[k] >= angle[k + 1]
    ]
    assert len(peaks) >= 3
    first, last = (_refined_peak(t, angle, k, step) for k in (peaks[0], peaks[-1]))
    decay = np.log(first[1] / last[1]) / (last[0] - first[0])
    assert decay == pytest.approx(SIGMA, rel=1e-3)


def _refined_peak(t: np.ndarray, y: np.ndarray, k: int, step: float) -> tuple[float, float]:
    """Time and height of the maximum of the parabola through samples `k - 1, k, k + 1`."""
    before, here, after = y[k - 1], y[k], y[k + 1]
    shift = 0.5 * (before - after) / (before - 2.0 * here + after)  # in steps
    return float(t[k] + shift * step), float(here - 0.25 * (before - after) * shift)


def test_planar_vacuum_throw_is_a_parabola() -> None:
    """No aerodynamic load at all (zero slope, damping and drag): a horizontal throw falls as
    `z = g t^2 / 2` and the body, free of torque, keeps its attitude."""
    g = 9.80665
    rigid = _rigid(c_n_alpha=0.0, c_mq=0.0, c_d=0.0)
    result = _fly(rigid, _pitched_up_state(math.radians(10.0)), 5.0, 0.05, gravity=FlatGravity(g))
    t = result.trajectory.t
    pos = result.trajectory.y[0, :, 0:3]
    np.testing.assert_allclose(pos[:, 0], SPEED * t, rtol=ANALYTIC.rtol)
    np.testing.assert_allclose(pos[:, 2], -1000.0 + 0.5 * g * t**2, rtol=1e-9)
    np.testing.assert_allclose(_pitch_angle(result.trajectory.y), math.radians(10.0), atol=1e-12)
