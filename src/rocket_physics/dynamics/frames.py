"""`dynamics/frames.py` -- L2: NED / body / rail frame definitions and transforms (§7).

M1 (§5.4.1) needs exactly one frame fact: the rail's own orientation gives the vehicle's
*initial* flight-path angle and heading. While the vehicle is on the rail (`rail.tex`
"Simplified", `rhs_point.py::make_point_mass_rail_rhs`) the attitude is locked to exactly these
values; once the rail is cleared, M1's attitude equals its velocity direction (alpha identically
zero by construction) and takes over from them as initial conditions.
`Site.rail_elevation`/`rail_azimuth` (degrees, `config/site.py`) and M1's own `theta`/`psi`
(radians, §5.4.1) use the same physical convention -- both measure "how far above the
horizontal" and "compass heading" -- so converting between them is a unit conversion, not a
model, and that is the whole of what this module does for M1.

Body-frame axes and a full rail-to-ground(NED) rotation matrix are M2+ scope (`rhs_planar.py`,
`rhs_6dof.py` need a real attitude to rotate); not built here.
"""

from __future__ import annotations

import numpy as np
from scipy.special import cosdg, sindg


def rail_direction_ned(elevation_deg: float, azimuth_deg: float) -> np.ndarray:
    """Unit vector along the rail in (North, East, Down). `cosdg`/`sindg` are exact at multiples
    of 90 degrees, so a 90 degree rail has no horizontal part at all."""
    horizontal = cosdg(elevation_deg)
    return np.array(
        [
            horizontal * cosdg(azimuth_deg),
            horizontal * sindg(azimuth_deg),
            -sindg(elevation_deg),
        ]
    )


def rail_elevation_to_flight_path_angle(rail_elevation_deg: float) -> float:
    """`Site.rail_elevation` (degrees above horizontal, 0-90) -> M1's `theta0` (radians,
    §5.4.1). Exact: 90 degrees (vertical rail) gives `theta0 = pi/2`; 0 degrees (horizontal)
    gives `theta0 = 0`."""
    return float(np.deg2rad(rail_elevation_deg))


def rail_azimuth_to_heading(rail_azimuth_deg: float) -> float:
    """`Site.rail_azimuth` (degrees, compass bearing 0-360) -> M1's `psi0` (radians, §5.4.1).
    M1 (`d=3`) holds `psi` constant at this value for the whole flight: no side force means
    heading never changes (§5.4.1's `dpsi/dt = 0`)."""
    return float(np.deg2rad(rail_azimuth_deg))
