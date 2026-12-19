"""`models/aerodynamics/openrocket/buildup.py` (RP-028, architecture §7.1/§7.8): assembly of the
zero-angle-of-attack drag coefficient, `C_X0 = C_D0` (thesis eq. 3.97), from the per-term modules.

**Reference area.** Every term of `DragBreakdown` is referenced to `S_ref`
(`geometry.reference_area`). All owning modules but one already return `S_ref` values; the
exception is `nose_pressure_cd` (nose's own frontal area), rescaled here in `_nose_pressure`.

**Burning switch.** `C_base` subtracts the motor exit area while the motor thrusts. The geometry
does not know the motor, so the caller passes `motor_exit_area` (`Motor.nozzle_exit_area`);
asking for `burning=True` without one is an error rather than a silent coasting answer.

Layering: L1, imports only sibling L1 modules and `config.geometry` (L0).
"""

# Implements: eq:aero:area-conversion
# Implements: eq:aero:cx0-buildup

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket.base import base_cd, base_step_cd
from rocket_physics.models.aerodynamics.openrocket.fins_drag import fin_pressure_cd
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference
from rocket_physics.models.aerodynamics.openrocket.friction import friction_cd
from rocket_physics.models.aerodynamics.openrocket.nose_wave import nose_pressure_cd
from rocket_physics.models.aerodynamics.openrocket.parasitic import parasitic_cd
from rocket_physics.models.aerodynamics.openrocket.transitions import transition_pressure_cd


@dataclass(frozen=True)
class DragBreakdown:
    """Per-term drag coefficients, every one referenced to `S_ref` (module docstring)."""

    mach: np.ndarray
    friction: np.ndarray  # C_fric
    nose_pressure: np.ndarray  # C_nose
    transition_pressure: np.ndarray  # C_trans, summed over the mid and tail transitions
    base: np.ndarray  # C_base, aft-most area with the motor exit subtracted
    base_step: np.ndarray  # annulus steps between components; zero on a clean vehicle
    fin_pressure: np.ndarray  # C_fin,press
    parasitic: np.ndarray  # C_parasitic
    # True if a shoulder transition was evaluated above Mach 1 (its model is subsonic-only).
    supersonic_shoulder_warning: bool = False

    @property
    def total(self) -> np.ndarray:
        """C_X0 = C_D0 = C_A0 at zero angle of attack: the sum of the seven terms."""
        return (
            self.friction
            + self.nose_pressure
            + self.transition_pressure
            + self.base
            + self.base_step
            + self.fin_pressure
            + self.parasitic
        )


def _motor_area_in_use(burning: bool, motor_exit_area: float) -> float:
    """The exit area that cancels part of the base drag: zero while coasting."""
    if not burning:
        return 0.0
    if motor_exit_area <= 0.0:
        raise ModelError(
            "drag_buildup: burning=True needs motor_exit_area > 0 (Motor.nozzle_exit_area); "
            f"got {motor_exit_area!r}."
        )
    return motor_exit_area


def _nose_pressure(geometry: VehicleGeometry, mach: np.ndarray) -> np.ndarray:
    """Nose pressure drag rescaled to `S_ref`: `nose_pressure_cd` is referenced to the nose's
    own frontal area, which differs from `S_ref` whenever the nose is not the widest part."""
    nose = geometry.nose
    cd_nose_area = nose_pressure_cd(
        nose.shape,
        nose.shape_parameter,
        geometry.nose_fineness_ratio,
        nose.joint_angle_deg,
        mach,
    )
    nose_frontal_area = math.pi / 4.0 * nose.base_diameter**2
    return cd_nose_area * nose_frontal_area / geometry.reference_area


def _transition_pressure(geometry: VehicleGeometry, mach: np.ndarray) -> tuple[np.ndarray, bool]:
    """Sum the pressure drag of the mid and tail transitions, whichever are present."""
    total = np.zeros_like(mach)
    warning = False
    for transition in (geometry.mid_transition, geometry.tail_transition):
        if transition is None:
            continue
        cd, shoulder_warning = transition_pressure_cd(transition, geometry, mach)
        total = total + cd
        warning = warning or shoulder_warning
    return total, warning


def drag_buildup(
    geometry: VehicleGeometry,
    flow: FlowReference,
    mach: np.ndarray,
    *,
    burning: bool = False,
    motor_exit_area: float = 0.0,
) -> DragBreakdown:
    """(3.97): `C_X0 = C_fric + C_nose + C_trans + C_base + C_base,step + C_fin,press +
    C_parasitic`. No fin-body interference and no fin-tip vortex term (excluded by the method).

    Vectorised over `mach`. `motor_exit_area` is used only when `burning`.
    """
    mach_a = np.asarray(mach, dtype=float)
    s_ref = geometry.reference_area
    exit_area = _motor_area_in_use(burning, motor_exit_area)

    nose_cd = _nose_pressure(geometry, mach_a)
    transition_cd, shoulder_warning = _transition_pressure(geometry, mach_a)
    if geometry.launch_lug is None:
        parasitic = np.zeros_like(mach_a)
    else:
        parasitic = parasitic_cd(geometry.launch_lug, mach_a, reference_area=s_ref)

    return DragBreakdown(
        mach=mach_a,
        friction=friction_cd(geometry, flow, mach_a),
        nose_pressure=nose_cd,
        transition_pressure=transition_cd,
        base=base_cd(geometry, mach_a, motor_exit_area=exit_area, reference_area=s_ref),
        base_step=base_step_cd(geometry, mach_a, reference_area=s_ref),
        fin_pressure=fin_pressure_cd(geometry.fins, geometry, mach_a),
        parasitic=parasitic,
        supersonic_shoulder_warning=shoulder_warning,
    )
