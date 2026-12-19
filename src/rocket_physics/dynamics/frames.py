"""`dynamics/frames.py` -- L2: the rail direction in the launch-site axes (North, East, Down).

`Site.rail_elevation` and `rail_azimuth` are degrees: elevation above the horizontal, azimuth the
compass bearing of the rail's horizontal part. The rest of the frames live in
`types/frames.py::LaunchFrame`.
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
