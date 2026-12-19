"""`CompositeGravity` (§17): wraps one `GravityMagnitudeModel` + one `GravityDirectionModel`
behind a single object that exposes both methods -- the shape `simulations/flight.py`'s call
site already expects (`gravity_adapter.magnitude`), extended with `.direction` for whichever
future RHS needs it. Adding a reserved magnitude or direction entry later (radial, J2,
ellipsoidal) is then one new small adapter file, never a new adapter per existing-partner
combination.

Assembled by the *caller* (`simulations/scenario_models.py`) from two
separately-resolved registry entries -- not itself a registered `ModelInfo` entry, and not a
registered family, in either of `"gravity_magnitude"`/`"gravity_direction"`.
Docs: dev/docs/latex/models/gravity.tex (§8.1); no `Implements:` line (pure delegation, no
equation of its own)."""

from __future__ import annotations

import numpy as np

from rocket_physics.models.protocols import GravityDirectionModel, GravityMagnitudeModel


class CompositeGravity:
    """Stateless (I4) delegation to the two wrapped adapters."""

    def __init__(self, magnitude: GravityMagnitudeModel, direction: GravityDirectionModel) -> None:
        self._magnitude = magnitude
        self._direction = direction

    def magnitude(self, altitude: np.ndarray) -> np.ndarray:
        return self._magnitude.magnitude(altitude)

    def direction(self, position: np.ndarray) -> np.ndarray:
        return self._direction.direction(position)
