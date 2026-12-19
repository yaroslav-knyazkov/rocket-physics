"""`State`: a state-vector *layout descriptor* — field names and their slices within the flat
state vector — not a per-step object (§5.2). `Trajectory` accessors are built against this
descriptor, so a metric written against named fields survives a later change of layout.

Layouts: `point` (the point mass, architecture-eci-frames §7), `planar` and `6dof` (deferred
placeholders that exist only to prove the layout-descriptor mechanism generalises — do not
extend them).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

Kind = Literal["point", "planar", "6dof"]

# A field is (name, width): width is the number of consecutive columns it occupies.
Field = tuple[str, int]


@dataclass(frozen=True)
class State:
    """A layout descriptor: `kind`, the ordered `fields` and the total `n_state`. `slices` maps
    each field name to its `slice` within the last axis of a `Trajectory.y` array of width
    `n_state`."""

    kind: Kind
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


def point_state() -> State:
    """The point mass: position and velocity as 3-vectors in the launch-site axes (North, East,
    Down) at ignition, plus mass. Always 3D; a vertical flight is a 90 degree rail."""
    fields: tuple[Field, ...] = (("pos", 3), ("vel", 3), ("mass", 1))
    return State(kind="point", fields=fields, n_state=7)


def planar_state() -> State:
    """Placeholder only (§5.4) — proves the mechanism generalises, M2's scope otherwise."""
    fields: tuple[Field, ...] = (
        ("pos", 2),
        ("vel", 2),
        ("pitch", 1),
        ("pitch_rate", 1),
        ("mass", 1),
    )
    return State(kind="planar", fields=fields, n_state=7)


def sixdof_state() -> State:
    """Placeholder only (§5.4) — proves the mechanism generalises, M3's scope otherwise."""
    fields: tuple[Field, ...] = (
        ("pos", 3),
        ("vel", 3),
        ("quat", 4),
        ("omega", 3),
        ("mass", 1),
    )
    return State(kind="6dof", fields=fields, n_state=14)
