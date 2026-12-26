"""Shared TEST-ONLY builders for the planar-fast edge-case flights (rigid body, a 6DOF row)."""

from __future__ import annotations

import numpy as np

from rocket_physics.dynamics.attitude import quat_from_matrix
from rocket_physics.dynamics.loads import BodyDragAxial, RigidBodyModels, ThrustGeometry
from rocket_physics.models.aerodynamics.lifting import NormalForceTable, TableLiftingAero
from rocket_physics.models.mass.properties import (
    MassProperties,
    MassPropertiesConfig,
    PrincipalMoments,
)


def models(**overrides: object) -> RigidBodyModels:
    mass = MassProperties(
        MassPropertiesConfig(
            dry_mass_kg=5.0,
            dry_cg_m=1.0,
            dry_inertia=PrincipalMoments(roll=0.01, pitch=1.5, yaw=1.5),
            propellant_mass_kg=0.5,
            propellant_station_m=1.5,
            propellant_inertia=PrincipalMoments(roll=0.001, pitch=0.02, yaw=0.02),
        )
    )
    fields: dict[str, object] = {
        "mass": mass,
        "lifting": TableLiftingAero(
            NormalForceTable(mach=(0.0, 3.0), c_n_alpha=(12.0, 12.0), x_cp_m=(1.4, 1.4))
        ),
        "axial": BodyDragAxial(lambda mach: 0.3 + 0.1 * mach),
        "reference_area": 0.02,
        "reference_diameter": 0.16,
        "c_lp": -0.5,
        "c_mq": -25.0,
        "thrust_geometry": ThrustGeometry(
            nozzle_station=2.0, offset_z=0.003, misalignment=0.01, azimuth=0.4
        ),
        "mass_flow_rate": lambda t: np.where(np.asarray(t) < 2.5, 0.2, 0.0),
    }
    fields.update(overrides)
    return RigidBodyModels(**fields)  # type: ignore[arg-type]


def state_row(
    pos: tuple[float, float, float],
    vel: tuple[float, float, float],
    mass: float,
    x_b: np.ndarray,
    y_b: np.ndarray,
    omega_b: tuple[float, float, float],
) -> np.ndarray:
    z_b = np.cross(x_b, y_b)
    y = np.zeros(14)
    y[0:3], y[3:6], y[6] = pos, vel, mass
    y[7:11] = quat_from_matrix(np.stack([x_b, y_b, z_b], axis=-1))
    y[11:14] = omega_b
    return y
