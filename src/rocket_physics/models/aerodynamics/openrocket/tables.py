"""`models/aerodynamics/openrocket/tables.py` (RP-028, architecture §10): pure packaging of the
drag and normal-force build-ups into the configs the existing aero adapters already read. No
physics lives here.

- `build_tabulated_aero_config` -- `C_X0(Ma)` as the Mach-only table `TabulatedAero` reads.
- `build_linearized_aero_config` -- `(c_x0, c_z_alpha)` at one reference Mach.
- `build_stability_diagnostics` -- `c_z_alpha(Ma)` and `x_cp(Ma)`; no adapter takes `x_cp`, so
  the caller pairs it with the centre of mass.

All coefficients are referenced to `S_ref` (see `buildup.py`).
"""

from __future__ import annotations

import warnings
from dataclasses import dataclass

import numpy as np

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.linearized import LinearizedAeroConfig
from rocket_physics.models.aerodynamics.openrocket.buildup import drag_buildup
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference
from rocket_physics.models.aerodynamics.openrocket.normal_force import normal_force_coefficients
from rocket_physics.models.aerodynamics.tabulated import TabulatedAeroConfig

# Fine through the transonic region where the curve changes quickly, coarser above Mach 1.3.
DEFAULT_MACH_GRID = np.concatenate([np.arange(5, 130) / 100.0, np.arange(26, 61) / 20.0])


@dataclass(frozen=True)
class StabilityDiagnostics:
    mach: np.ndarray
    c_z_alpha: np.ndarray  # normal-force slope, per radian, at S_ref
    x_cp: np.ndarray  # centre of pressure, m aft of the nose tip
    reference_diameter: float  # the caliber, m


def _require_valid_grid(mach: np.ndarray) -> None:
    # np.interp does not check its table; a bad grid would give silently wrong drag.
    if (
        mach.ndim != 1
        or mach.size == 0
        or not np.all(np.isfinite(mach))
        or np.any(mach < 0.0)
        or np.any(np.diff(mach) <= 0.0)
    ):
        raise ModelError(
            "tabulated aero table: mach must be a non-empty, finite, non-negative, "
            "strictly ascending 1-D array."
        )


def build_tabulated_aero_config(
    geometry: VehicleGeometry,
    flow: FlowReference,
    *,
    mach: np.ndarray,
    burning: bool = False,
    motor_exit_area: float = 0.0,
) -> TabulatedAeroConfig:
    """`C_X0(Ma)` from the build-up. Use `burning=True` (with the motor's `motor_exit_area`)
    for the thrusting table; a caller wanting both builds two tables."""
    mach_a = np.asarray(mach, dtype=float)
    _require_valid_grid(mach_a)
    breakdown = drag_buildup(
        geometry, flow, mach_a, burning=burning, motor_exit_area=motor_exit_area
    )
    if breakdown.supersonic_shoulder_warning:
        warnings.warn(
            "drag table above Mach 1 includes a shoulder transition; its model is "
            "subsonic-only, so the supersonic part of the table is an extrapolation.",
            stacklevel=2,
        )
    total = breakdown.total
    return TabulatedAeroConfig(mach=mach_a.tolist(), cx=total.tolist(), cz=None)


def build_linearized_aero_config(
    geometry: VehicleGeometry,
    flow: FlowReference,
    *,
    reference_mach: float,
    burning: bool = False,
    motor_exit_area: float = 0.0,
) -> LinearizedAeroConfig:
    """`(c_x0, c_z_alpha)` evaluated at one reference Mach -- the linearisation point."""
    mach = np.array([reference_mach], dtype=float)
    c_x0 = drag_buildup(
        geometry, flow, mach, burning=burning, motor_exit_area=motor_exit_area
    ).total[0]
    c_z_alpha = normal_force_coefficients(geometry, mach).c_z_alpha[0]
    return LinearizedAeroConfig(c_x0=float(c_x0), c_z_alpha=float(c_z_alpha))


def build_stability_diagnostics(
    geometry: VehicleGeometry, *, mach: np.ndarray
) -> StabilityDiagnostics:
    """`c_z_alpha(Ma)` and `x_cp(Ma)` plus the caliber needed to turn them into a margin."""
    mach_a = np.asarray(mach, dtype=float)
    breakdown = normal_force_coefficients(geometry, mach_a)
    return StabilityDiagnostics(
        mach=mach_a,
        c_z_alpha=breakdown.c_z_alpha,
        x_cp=breakdown.x_cp,
        reference_diameter=geometry.reference_diameter,
    )
