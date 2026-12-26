"""`Rocket` (§5.1): dry mass, geometry and the aerodynamics model selection — renamed from
`Vehicle` 2026-12-04, the user's own vocabulary, `architecture-stage2.md` §15/§22 D1.

`geometry` was retyped from a placeholder `dict[str, float]` bag to `VehicleGeometry`
(`config/geometry.py`, RP-017, OpenRocket-aerodynamics stage) -- the exact nose/body/fins
breakdown §5.1 called "indicative" is now fixed, and is the authority for
`reference_area`/`reference_diameter`/`length`: those three fields stay user-declared (kept,
mandatory -- §5.1's JSON-round-trip rule), but `_check_declared_references_match_geometry`
below now rejects a declaration that disagrees with what `geometry` implies. `inertia_dry`
is typed (roll/pitch/yaw) and `rigid_body` carries the rotational-dynamics inputs of planar and
6DOF flight (DE-A1, `architecture-dof-ekf.md` §10); both are optional for a point-mass flight.
"""

from __future__ import annotations

import math
from typing import ClassVar, Literal

import pydantic

from rocket_physics.config._base import ConfigModel
from rocket_physics.config.geometry import REFERENCE_CONSISTENCY_RTOL, VehicleGeometry
from rocket_physics.config.selection import AeroSelection


class InertiaDry(ConfigModel):
    """Principal moments of inertia of the dry rocket about its dry CG (kg m^2)."""

    refuses_unknown_keys: ClassVar[bool] = True

    roll: float = pydantic.Field(gt=0.0, allow_inf_nan=False)
    pitch: float = pydantic.Field(gt=0.0, allow_inf_nan=False)
    yaw: float = pydantic.Field(gt=0.0, allow_inf_nan=False)


class NormalForceTable(ConfigModel):
    """A user table (CFD, wind tunnel) of the normal-force slope and the centre of pressure
    against Mach; it overrides the OpenRocket build-up."""

    refuses_unknown_keys: ClassVar[bool] = True

    mach: list[float]
    c_n_alpha: list[float]  # per rad
    x_cp: list[float]  # m aft of the nose tip

    @pydantic.model_validator(mode="after")
    def _check_columns(self) -> NormalForceTable:
        if not (len(self.mach) == len(self.c_n_alpha) == len(self.x_cp)):
            raise ValueError(
                "normal_force_table mach, c_n_alpha and x_cp must be the same length "
                f"(got {len(self.mach)}, {len(self.c_n_alpha)} and {len(self.x_cp)})"
            )
        if len(self.mach) < 2:
            raise ValueError("normal_force_table needs at least two Mach points")
        if any(later <= earlier for earlier, later in zip(self.mach, self.mach[1:], strict=False)):
            raise ValueError("normal_force_table mach must be strictly increasing")
        return self


class AxialForceTable(ConfigModel):
    """A user table (CFD, wind tunnel) of the **body-axis** axial coefficient `C_A` against Mach
    and the total angle of attack; it overrides the OpenRocket multiplier. It is not the wind-axis
    drag (`C_A = C_D cos(alpha) - C_L sin(alpha)`), and it has to reach 180 degrees for a flight
    that turns over at apogee: there is no clamping."""

    refuses_unknown_keys: ClassVar[bool] = True

    mach: list[float]
    alpha_deg: list[float]  # total angle of attack, degrees, 0 <= alpha <= 180
    c_a: list[list[float]]  # c_a[i][j] at mach[i], alpha_deg[j]

    @pydantic.model_validator(mode="after")
    def _check_grid(self) -> AxialForceTable:
        if len(self.mach) < 2 or len(self.alpha_deg) < 2:
            raise ValueError("axial_table needs at least two Mach and two alpha_deg points")
        for name, values in (("mach", self.mach), ("alpha_deg", self.alpha_deg)):
            if any(later <= earlier for earlier, later in zip(values, values[1:], strict=False)):
                raise ValueError(f"axial_table {name} must be strictly increasing")
        if self.mach[0] < 0.0:
            raise ValueError("axial_table mach must not be negative")
        if self.alpha_deg[0] < 0.0 or self.alpha_deg[-1] > 180.0:
            raise ValueError("axial_table alpha_deg must lie between 0 and 180")
        if self.alpha_deg[0] > 0.0 or self.alpha_deg[-1] < 180.0:
            raise ValueError(
                "axial_table alpha_deg must span 0 to 180 degrees (a flight that turns over needs "
                f"every angle; it covers {self.alpha_deg[0]:g} to {self.alpha_deg[-1]:g} degrees)"
            )
        if len(self.c_a) != len(self.mach):
            raise ValueError(
                f"axial_table c_a needs one row per Mach (got {len(self.c_a)} rows for "
                f"{len(self.mach)} Mach values)"
            )
        for i, row in enumerate(self.c_a):
            if len(row) != len(self.alpha_deg):
                raise ValueError(
                    f"axial_table c_a row {i} needs one column per alpha_deg (got {len(row)} "
                    f"columns for {len(self.alpha_deg)} alpha values)"
                )
        return self


class RigidBodySpec(ConfigModel):
    """The rotational-dynamics inputs of planar and 6DOF flight. No physical default: the
    damping derivatives have to be given. `c_lp` is checked by `Scenario` (6dof only)."""

    refuses_unknown_keys: ClassVar[bool] = True

    c_mq: float = pydantic.Field(allow_inf_nan=False)  # pitch/yaw damping derivative, per rad
    c_lp: float | None = pydantic.Field(default=None, allow_inf_nan=False)  # roll damping
    c_l0: float = pydantic.Field(default=0.0, allow_inf_nan=False)  # roll forcing (fin cant)
    normal_force: Literal["buildup", "table"] = "buildup"
    normal_force_table: NormalForceTable | None = None
    axial: Literal["openrocket", "table"] = "openrocket"  # the body-axis C_A(Ma, alpha) source
    axial_table: AxialForceTable | None = None
    jet_damping: bool = True

    @pydantic.model_validator(mode="after")
    def _check_axial_source(self) -> RigidBodySpec:
        if self.axial == "table" and self.axial_table is None:
            raise ValueError('axial = "table" needs an axial_table')
        if self.axial == "openrocket" and self.axial_table is not None:
            raise ValueError(
                'axial_table is only used with axial = "table"; set it, or remove the table'
            )
        return self

    @pydantic.model_validator(mode="after")
    def _check_normal_force_source(self) -> RigidBodySpec:
        if self.normal_force == "table" and self.normal_force_table is None:
            raise ValueError('normal_force = "table" needs a normal_force_table')
        if self.normal_force == "buildup" and self.normal_force_table is not None:
            raise ValueError(
                'normal_force_table is only used with normal_force = "table"; '
                "set it, or remove the table"
            )
        return self


class Rocket(ConfigModel):
    dry_mass: float = pydantic.Field(gt=0.0)
    reference_area: float = pydantic.Field(gt=0.0)
    reference_diameter: float = pydantic.Field(gt=0.0)
    length: float = pydantic.Field(gt=0.0)
    cg_dry: float = pydantic.Field(ge=0.0)
    # Both are needed only for planar/6dof flight; `Scenario` says so when they are missing.
    inertia_dry: InertiaDry | None = None
    rigid_body: RigidBodySpec | None = None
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
