"""`State`: a state-vector *layout descriptor* — field names and their slices within the flat
state vector — not a per-step object (§5.2). `Trajectory` accessors are built against this
descriptor, so a metric written against named fields survives a later change of layout.

Layouts (§5.4): `point` (M1), `point_cartesian` (the vector point mass that replaces it,
architecture-eci-frames §7), `planar` and `6dof` (deferred placeholders that exist only to prove
the layout-descriptor mechanism generalises — do not extend them).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

from rocket_physics.errors import ConfigError

Kind = Literal["point", "point_cartesian", "planar", "6dof"]

# A field is (name, width): width is the number of consecutive columns it occupies. Point-layout
# fields are all scalars (width 1); planar/6dof group a vector quantity (e.g. `pos`) under one
# name with width > 1.
Field = tuple[str, int]


@dataclass(frozen=True)
class State:
    """A layout descriptor: `kind`, the spatial dimension `d` (point layout only, else `None`),
    the ordered `fields` and the total `n_state`. `slices` maps each field name to its `slice`
    within the last axis of a `Trajectory.y` array of width `n_state`."""

    kind: Kind
    d: int | None
    fields: tuple[Field, ...]
    n_state: int

    @property
    def slices(self) -> dict[str, slice]:
        out: dict[str, slice] = {}
        start = 0
        for name, width in self.fields:
            out[name] = slice(start, start + width)
            start += width
        return out


def point_state(*, d: int) -> State:
    """The M1 flight-path-angle parameterisation (§5.4.1). `d=1` drops the dtheta/dt equation —
    theta is identically pi/2 and is not a stored state column; `d=3` adds a constant heading
    psi (orientation of the trajectory plane, not out-of-plane motion)."""
    names: tuple[str, ...]
    if d == 1:
        names = ("h", "V", "mass")
    elif d == 2:
        names = ("x", "h", "V", "theta", "mass")
    elif d == 3:
        names = ("x", "y", "h", "V", "theta", "psi", "mass")
    else:
        raise ConfigError(f"point_state: d must be 1, 2 or 3 (got {d!r})")
    fields = tuple((name, 1) for name in names)
    return State(kind="point", d=d, fields=fields, n_state=len(names))


def point_cartesian_state() -> State:
    """The vector point mass (architecture-eci-frames §7): position and velocity as 3-vectors
    in the launch-site axes (North, East, Down) at ignition, plus mass. Always 3D; a vertical
    flight is a 90 degree rail."""
    fields: tuple[Field, ...] = (("pos", 3), ("vel", 3), ("mass", 1))
    return State(kind="point_cartesian", d=None, fields=fields, n_state=7)


def planar_state() -> State:
    """Placeholder only (§5.4) — proves the mechanism generalises, M2's scope otherwise."""
    fields: tuple[Field, ...] = (
        ("pos", 2),
        ("vel", 2),
        ("pitch", 1),
        ("pitch_rate", 1),
        ("mass", 1),
    )
    return State(kind="planar", d=None, fields=fields, n_state=7)


def sixdof_state() -> State:
    """Placeholder only (§5.4) — proves the mechanism generalises, M3's scope otherwise."""
    fields: tuple[Field, ...] = (
        ("pos", 3),
        ("vel", 3),
        ("quat", 4),
        ("omega", 3),
        ("mass", 1),
    )
    return State(kind="6dof", d=None, fields=fields, n_state=14)
