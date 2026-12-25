"""What the sensors sense. Vectors are `(..., 3)`; gravity `g` is the vector, Down positive in NED.

Implements: eq:sensors:specific-force
Docs: dev/docs/latex/models/sensors.tex.
"""

from __future__ import annotations

import numpy as np


def specific_force(acceleration: np.ndarray, g: np.ndarray) -> np.ndarray:
    """`f = a - g`: what an accelerometer feels. At rest it is `-g` (it reads +g0 upward), in free
    fall it is 0."""
    return np.asarray(acceleration, dtype=float) - np.asarray(g, dtype=float)


def axial(vector: np.ndarray, axis: np.ndarray) -> np.ndarray:
    """The component of `vector` along the unit `axis`: `vector . axis`."""
    return np.sum(np.asarray(vector, dtype=float) * np.asarray(axis, dtype=float), axis=-1)
