"""`Rocket` (§5.1): dry mass, geometry and the aerodynamics model selection — renamed from
`Vehicle` 2026-12-04, the user's own vocabulary, `architecture-stage2.md` §15/§22 D1.

`geometry` was retyped from a placeholder `dict[str, float]` bag to `VehicleGeometry`
(`config/geometry.py`, RP-017, OpenRocket-aerodynamics stage) -- the exact nose/body/fins
breakdown §5.1 called "indicative" is now fixed, and is the authority for
`reference_area`/`reference_diameter`/`length`: those three fields stay user-declared (kept,
mandatory -- §5.1's JSON-round-trip rule), but `_check_declared_references_match_geometry`
below now rejects a declaration that disagrees with what `geometry` implies. `inertia_dry`
stays a plain `dict[str, float]` -- RP-017's scope is geometry only.
"""

from __future__ import annotations

import math

import pydantic

from rocket_physics.config._base import ConfigModel
from rocket_physics.config.geometry import REFERENCE_CONSISTENCY_RTOL, VehicleGeometry
from rocket_physics.config.selection import AeroSelection


class Rocket(ConfigModel):
    dry_mass: float = pydantic.Field(gt=0.0)
    reference_area: float = pydantic.Field(gt=0.0)
    reference_diameter: float = pydantic.Field(gt=0.0)
    length: float = pydantic.Field(gt=0.0)
    cg_dry: float = pydantic.Field(ge=0.0)
    inertia_dry: dict[str, float] = {}
    geometry: VehicleGeometry
    aero: AeroSelection

    @pydantic.model_validator(mode="after")
    def _check_declared_references_match_geometry(self) -> Rocket:
        """Declared `reference_area`/`reference_diameter`/`length` must agree with what
        `geometry` implies, within `REFERENCE_CONSISTENCY_RTOL`. `geometry` is the authority;
        these fields are a declaration, and a disagreement is a build error -- this is the fix
        for the "d_ref hardcoded ~10x off from the true max-body-diameter" bug class found in
        the user's own MATLAB reference files during this stage's discovery work."""
        derived_diameter = self.geometry.reference_diameter
        derived_area = self.geometry.reference_area
        derived_length = self.geometry.total_length
        max_diameter_component = self.geometry.max_diameter_component

        diameter_matches = math.isclose(
            self.reference_diameter, derived_diameter, rel_tol=REFERENCE_CONSISTENCY_RTOL
        )
        if not diameter_matches:
            raise ValueError(
                f"reference_diameter={self.reference_diameter!r} does not match "
                f"geometry.reference_diameter={derived_diameter!r} "
                f"(max diameter set by {max_diameter_component})"
            )
        if not math.isclose(self.reference_area, derived_area, rel_tol=REFERENCE_CONSISTENCY_RTOL):
            raise ValueError(
                f"reference_area={self.reference_area!r} does not match "
                f"geometry.reference_area={derived_area!r}, which is pi/4 * "
                f"reference_diameter**2 with reference_diameter set by "
                f"{max_diameter_component} (={derived_diameter!r})"
            )
        if not math.isclose(self.length, derived_length, rel_tol=REFERENCE_CONSISTENCY_RTOL):
            raise ValueError(
                f"length={self.length!r} does not match geometry.total_length={derived_length!r}"
            )
        return self
