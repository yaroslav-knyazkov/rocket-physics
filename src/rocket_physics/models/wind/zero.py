"""The `wind` test adapter (§4.2 Seam 3): no wind, ever. Docs: dev/docs/latex/models/wind.tex
(§8.1, RP-007); no `Implements:` line — a test double has no equation of its own."""

from __future__ import annotations

import numpy as np
import pydantic


class ZeroWindConfig(pydantic.BaseModel):
    pass


class ZeroWind:
    """Stateless (I4)."""

    def __init__(self, config: ZeroWindConfig) -> None:
        del config  # nothing to configure; kept for a uniform adapter constructor signature

    def velocity(self, altitude: np.ndarray, t: np.ndarray) -> np.ndarray:
        shape = np.broadcast_shapes(np.shape(altitude), np.shape(t))
        return np.zeros((*shape, 3))
