"""Plain-language hints appended to a validation error when a scenario was written for the old
schema: free-form `rocket.geometry` keys and no `motor.propellant_station`. Pydantic's own
"Field required" does not say what a field means, its unit, or where it is measured from.

Internal to `config/` (leading underscore); `_base.ConfigModel.validate` is the only caller.
"""

from __future__ import annotations

import pydantic

_REFERENCE_POINT = "in metres aft of the nose tip (the nose tip is x = 0)"
_MIGRATION_NOTE = "dev/docs/scenario-migration-stage4.md"

# Last path elements of the missing field -> what to add.
_HINTS_BY_LOCATION: dict[tuple[str, ...], str] = {
    ("geometry", "nose"): (
        "add a [rocket.geometry.nose] table: length (m), base_diameter (m) and shape "
        "(conical, ogive, ellipsoid, power, parabolic or haack)."
    ),
    ("geometry", "forward_tube"): (
        "add a [rocket.geometry.forward_tube] table: length (m) and diameter (m)."
    ),
    ("geometry", "fins"): (
        "add a [rocket.geometry.fins] table: count, root_chord, tip_chord, semispan, "
        "sweep_length and thickness (all in metres), profile (square, rounded or airfoil), "
        f"and station (root leading edge, {_REFERENCE_POINT})."
    ),
    ("propellant_station",): (
        "add motor.propellant_station: the axial position of the propellant "
        f"{_REFERENCE_POINT}, 0 or more."
    ),
    ("rigid_body", "c_mq"): (
        "add rocket.rigid_body.c_mq: the pitch/yaw damping derivative per radian "
        "(negative; there is no default). 6dof flight also needs rocket.rigid_body.c_lp."
    ),
}

_GEOMETRY_GENERAL_HINT = (
    f"Geometry lengths are in metres and stations are {_REFERENCE_POINT}. The old free-form "
    "geometry keys (nose_length, body_length, fin_count, ...) are no longer used: replace them "
    f"with the typed tables above. See {_MIGRATION_NOTE}."
)


def schema_version_hint(version: int) -> str:
    """What to do with a scenario whose `schema_version` this build does not read."""
    if version == 1:
        return (
            "schema_version = 1 is no longer read: change it to schema_version = 2. No other "
            "field of the scenario changed and the physics is the same. What changed is the "
            "stored trajectory: its columns are now (pos, vel, mass) in the launch-site axes "
            "(North, East, Down) instead of (x, y, h, V, theta, psi, mass), so results saved "
            f"with version 1 must be run again. See {_MIGRATION_NOTE}."
        )
    return f"schema_version = {version} is not read by this build; use schema_version = 2."


def missing_field_hints(error: pydantic.ValidationError) -> list[str]:
    """One hint line per missing old-schema field, plus a general geometry line if any
    geometry table is missing. Empty for every other kind of error."""
    lines: list[str] = []
    geometry_missing = False
    for item in error.errors():
        if item["type"] != "missing":
            continue
        location = tuple(str(part) for part in item["loc"])
        for suffix, hint in _HINTS_BY_LOCATION.items():
            if location[-len(suffix) :] == suffix:
                path = ".".join(location)
                lines.append(f"{path}: {hint}")
                geometry_missing = geometry_missing or suffix[0] == "geometry"
    if geometry_missing:
        lines.append(_GEOMETRY_GENERAL_HINT)
    return lines
