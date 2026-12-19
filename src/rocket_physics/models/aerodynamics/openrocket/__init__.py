"""`models/aerodynamics/openrocket/` (RP-018+, OpenRocket-aerodynamics stage, §5.1): the new,
pure, un-registered L1 subpackage the stage's architecture doc lays out — nose/transition shape
profiles (`shapes.py`), the fixed-altitude flow reference (`flow.py`), skin friction
(`friction.py`), the blunt-cylinder stagnation curve (`stagnation.py`), the Stoney `C_3` tables
(`stoney_data.py`), nose-cone pressure drag (`nose_wave.py`), the drag assembly (`buildup.py`),
the normal-force build-up (`normal_force.py`) and the adapter-config builders (`tables.py`).
This subpackage is a pure source of coefficients; it is not an `AeroModel` and is not registered.

Public surface (§5.3): re-exports exactly the names each module "owns" (architecture §5.2), so
callers write `from rocket_physics.models.aerodynamics.openrocket import shapes` or import the
re-exported names directly from this package, never reach into a module's private helpers.
"""

from __future__ import annotations

from rocket_physics.models.aerodynamics.openrocket import shapes, stoney_data
from rocket_physics.models.aerodynamics.openrocket.buildup import DragBreakdown, drag_buildup
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference
from rocket_physics.models.aerodynamics.openrocket.friction import (
    friction_cd,
    skin_friction_coefficient,
)
from rocket_physics.models.aerodynamics.openrocket.normal_force import (
    NormalForceBreakdown,
    normal_force_coefficients,
)
from rocket_physics.models.aerodynamics.openrocket.nose_wave import nose_pressure_cd
from rocket_physics.models.aerodynamics.openrocket.shapes import (
    enclosed_volume,
    planform_area,
    radius_at,
    wetted_area,
)
from rocket_physics.models.aerodynamics.openrocket.stagnation import (
    stagnation_cd,
    stagnation_pressure_ratio,
)
from rocket_physics.models.aerodynamics.openrocket.stoney_data import c3_at
from rocket_physics.models.aerodynamics.openrocket.tables import (
    build_linearized_aero_config,
    build_stability_diagnostics,
    build_tabulated_aero_config,
)

__all__ = [
    "DragBreakdown",
    "drag_buildup",
    "NormalForceBreakdown",
    "normal_force_coefficients",
    "build_tabulated_aero_config",
    "build_linearized_aero_config",
    "build_stability_diagnostics",
    "shapes",
    "radius_at",
    "wetted_area",
    "enclosed_volume",
    "planform_area",
    "FlowReference",
    "skin_friction_coefficient",
    "friction_cd",
    "stagnation_pressure_ratio",
    "stagnation_cd",
    "stoney_data",
    "c3_at",
    "nose_pressure_cd",
]
