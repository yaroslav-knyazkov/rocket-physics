"""Static margin (RP-030, architecture §9.3): how far ahead of the centre of pressure the centre
of mass sits, in calibers. Pure functions over arrays.

This module does not import any aerodynamics or mass code: `x_cp` enters as a number (or an
array), and the centre of mass enters as anything with a `station(t)` method. The caller
composes the pieces.

No `Implements:` line yet: `dev/docs/latex` has no `eq:aero:static-margin` label (only the
section `sec:analysis:metrics:static-margin`); adding it is a LaTeX task.
"""

from __future__ import annotations

import math
from typing import Protocol

import numpy as np

from rocket_physics.errors import ConfigError


class _HasStation(Protocol):
    def station(self, t: np.ndarray) -> np.ndarray: ...


def static_margin(
    x_cp: np.ndarray | float, x_cm: np.ndarray | float, reference_diameter: float
) -> np.ndarray:
    """`SM = (x_cp - x_cm) / d_ref`, in calibers. Both stations are measured aft of the nose
    tip, in metres; positive means the vehicle is stable (CP behind CM)."""
    if not (math.isfinite(reference_diameter) and reference_diameter > 0.0):
        raise ConfigError(f"reference_diameter must be > 0, got {reference_diameter!r}")
    return (np.asarray(x_cp, dtype=float) - np.asarray(x_cm, dtype=float)) / reference_diameter


def static_margin_history(
    t: np.ndarray,
    *,
    x_cp: np.ndarray | float,
    centre_of_mass: _HasStation,
    reference_diameter: float,
) -> np.ndarray:
    """`SM(t)`: the static margin at each time, as the propellant burns off. `x_cp` is a single
    number or one value per time sample."""
    t_arr = np.asarray(t, dtype=float)
    return static_margin(x_cp, centre_of_mass.station(t_arr), reference_diameter)
