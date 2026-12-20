"""Drag a brake adds to the body's own. `ext` is the extension, 0 closed to 1 open, and every
coefficient is on the rocket's `S_ref` (data given on the brake area: multiply by `A_brake / S_ref`
first). Each model gives the increment `dC_D(flow, ext)`:

    constant           dC_D = dC ext
    linearized         dC_D = c(M, alpha) ext
    increment-table    dC_D = c_a(M, ext)
    table              dC_D = C_D(M, alpha, ext) - C_D(M, alpha, 0)

Tables are linear interpolation, inputs clamped to the axes, read at `|alpha|`. A table is a flat
list with the **last axis fastest**, in the order (mach, alpha, extension); without `alpha` that
axis is absent.

Implements: eq:aero:airbrake-models
Docs: dev/docs/latex/models/aerodynamics.tex.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from typing import Protocol, runtime_checkable

import numpy as np
import pydantic
from scipy.interpolate import RegularGridInterpolator

from rocket_physics.errors import ConfigError
from rocket_physics.models.protocols import FlowState


@runtime_checkable
class AirbrakeDrag(Protocol):
    depends_on_mach: bool

    def increment(self, flow: FlowState, extension: np.ndarray) -> np.ndarray: ...


class _Table:
    """Linear interpolation on a regular grid; a point outside an axis is moved to its end."""

    def __init__(self, axes: Sequence[Sequence[float]], values: Sequence[float]) -> None:
        for axis in axes:
            if len(axis) < 2 or np.any(np.diff(axis) <= 0.0):
                raise ConfigError("table axes need at least 2 strictly increasing nodes")
        shape = tuple(len(axis) for axis in axes)
        if len(values) != np.prod(shape):
            raise ConfigError(f"table has {len(values)} values, its axes need {np.prod(shape)}")
        self._axes = [np.asarray(axis, dtype=float) for axis in axes]
        self._interpolate = RegularGridInterpolator(self._axes, np.reshape(values, shape))

    def __call__(self, *coordinates: np.ndarray) -> np.ndarray:
        grids = np.broadcast_arrays(*(np.asarray(c, dtype=float) for c in coordinates))
        clamped = [np.clip(g, axis[0], axis[-1]) for g, axis in zip(grids, self._axes)]
        return np.asarray(self._interpolate(np.stack(clamped, axis=-1)))


class ConstantAirbrakeConfig(pydantic.BaseModel):
    model_config = pydantic.ConfigDict(extra="forbid")  # a misspelt key is an error, not ignored

    delta_cd: float


class ConstantAirbrake:
    """The extra drag grows with the extension, so a moving brake does not make the drag jump."""

    depends_on_mach = False

    def __init__(self, config: ConstantAirbrakeConfig) -> None:
        self._delta_cd = config.delta_cd

    def increment(self, flow: FlowState, extension: np.ndarray) -> np.ndarray:
        return self._delta_cd * extension


class LinearizedAirbrakeConfig(pydantic.BaseModel):
    model_config = pydantic.ConfigDict(extra="forbid")

    mach: list[float]
    slope: list[float]
    alpha: list[float] | None = None


class LinearizedAirbrake:
    """`slope(mach, alpha)`: a table or your own formula."""

    def __init__(
        self, slope: Callable[[np.ndarray, np.ndarray], np.ndarray], depends_on_mach: bool = True
    ) -> None:
        self._slope = slope
        self.depends_on_mach = depends_on_mach

    @classmethod
    def from_config(cls, config: LinearizedAirbrakeConfig) -> LinearizedAirbrake:
        if config.alpha is None:
            table = _Table([config.mach], config.slope)
            return cls(lambda mach, alpha: table(mach))
        table = _Table([config.mach, config.alpha], config.slope)
        return cls(lambda mach, alpha: table(mach, np.abs(alpha)))

    def increment(self, flow: FlowState, extension: np.ndarray) -> np.ndarray:
        return self._slope(flow.mach, flow.angle_of_attack) * extension


def flat_plate_slope(brake_area: float, reference_area: float, plate_cd: float = 1.28) -> float:
    """`c = plate_cd A_brake / S_ref`: the brake as a flat plate across the flow."""
    return plate_cd * brake_area / reference_area


class IncrementTableAirbrakeConfig(pydantic.BaseModel):
    model_config = pydantic.ConfigDict(extra="forbid")

    mach: list[float]
    extension: list[float]
    increment: list[float]


class IncrementTableAirbrake:
    """The nonlinear option: the added drag `c_a(M, ext)` read from a table."""

    depends_on_mach = True

    def __init__(self, config: IncrementTableAirbrakeConfig) -> None:
        self._table = _Table([config.mach, config.extension], config.increment)

    def increment(self, flow: FlowState, extension: np.ndarray) -> np.ndarray:
        return self._table(flow.mach, extension)


class TableAirbrakeConfig(pydantic.BaseModel):
    model_config = pydantic.ConfigDict(extra="forbid")

    mach: list[float]
    extension: list[float]
    cd: list[float]
    alpha: list[float] | None = None


class TableAirbrake:
    """A measured `C_D(M, alpha, ext)`; the brake adds its difference from the closed brake, so the
    interaction of brake and body that the data holds is kept."""

    depends_on_mach = True

    def __init__(self, config: TableAirbrakeConfig) -> None:
        if config.alpha is None:
            self._table = _Table([config.mach, config.extension], config.cd)
        else:
            self._table = _Table([config.mach, config.alpha, config.extension], config.cd)
        self._has_alpha = config.alpha is not None

    def _cd(self, flow: FlowState, extension: np.ndarray) -> np.ndarray:
        if self._has_alpha:
            return self._table(flow.mach, np.abs(flow.angle_of_attack), extension)
        return self._table(flow.mach, extension)

    def increment(self, flow: FlowState, extension: np.ndarray) -> np.ndarray:
        return self._cd(flow, extension) - self._cd(flow, np.zeros_like(extension))
