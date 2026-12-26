"""`models/aerodynamics/lifting.py` -- normal-force data for the rotating-body models, behind the
`LiftingAero` contract (architecture-dof-ekf.md section 4.4): `normal_slope(mach)` returns
`(C_N_alpha per rad, x_cp m aft of the nose)` in the limit `alpha -> 0`, and
`normal_force(mach, alpha_t)` (architecture-alpha-drag.md 6.2) returns `(C_N, x_cp)` at the total
angle of attack.

Two adapters:

- `BuildupLiftingAero`: the OpenRocket build-up (`normal_force_coefficients`,
  `normal_force_at_alpha`), valid up to Mach 3. The alpha dependence is analytic, so only the
  Mach curves (fin slope terms, fin CP) are tabulated.
- `TableLiftingAero`: user data (CFD or other) as `mach`, `c_n_alpha`, `x_cp` columns, linearly
  interpolated; a table defines a slope only, so `C_N = c_n_alpha(Ma) alpha`. It overrides the
  build-up when given.

Both raise `ModelError` for a Mach number the data does not cover (decision D4): no clamping,
no extrapolation, no warning-and-continue.

The existing `AeroModel.coefficients().lift` is not used for moments: its meaning differs between
the `linearized` and `tabulated` models, so this contract is separate and explicit.
"""

from __future__ import annotations

import numpy as np
import pydantic

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket.normal_force import (
    MAX_MACH,
    AlphaModel,
    body_lift_terms,
    body_normal_terms,
    combine_normal_force,
    combine_normal_force_float,
    fin_slope_terms,
    fin_station,
    normal_force_at_alpha,
    normal_force_coefficients,
)

#: Points of the Mach table of `BuildupLiftingAero` over `0..MAX_MACH` (a step of 1e-4).
TABLE_POINTS = 30001


class BuildupLiftingAero:
    """Normal-force slope and centre of pressure from the vehicle geometry."""

    def __init__(self, geometry: VehicleGeometry) -> None:
        self._geometry = geometry
        # exact cache: the body integrals do not depend on Mach, only the fins do
        self._body_terms = body_normal_terms(geometry)
        self._alpha_model = AlphaModel.from_terms(self._body_terms, body_lift_terms(geometry))
        # The flight asks for the slope at every right-hand-side call; the build-up is a pile of
        # small-array numpy calls, so it is tabulated once on a fine Mach grid and interpolated
        # (the error is bounded in `tests/unit/models/test_lifting.py`).
        self._grid = np.linspace(0.0, MAX_MACH, TABLE_POINTS)
        breakdown = normal_force_coefficients(geometry, self._grid, self._body_terms)
        self._slope, self._x_cp = breakdown.c_z_alpha, breakdown.x_cp
        # the fin curves of the normal force at an angle of attack: S_F = s0 + s1 a + s2 a^2, X_F
        self._s0, self._s1, self._s2 = fin_slope_terms(geometry, self._grid)
        self._x_fin = fin_station(geometry, self._grid)
        # the same four curves as Python lists for the scalar path (a uniform grid: the cell of a
        # Mach number is an index, no search)
        self._lists = (
            self._s0.tolist(),
            self._s1.tolist(),
            self._s2.tolist(),
            self._x_fin.tolist(),
        )
        self._cells_per_mach = (TABLE_POINTS - 1) / MAX_MACH

    def exact_normal_slope(self, mach: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """The build-up evaluated at `mach` itself, no table (for tests and for Mach numbers the
        table does not cover, which the build-up then refuses)."""
        breakdown = normal_force_coefficients(
            self._geometry, np.asarray(mach, dtype=float), self._body_terms
        )
        return breakdown.c_z_alpha, breakdown.x_cp

    def normal_slope(self, mach: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        mach_a = np.asarray(mach, dtype=float)
        if not (np.all(mach_a >= 0.0) and np.all(mach_a <= MAX_MACH)):  # also NaN: the build-up
            return self.exact_normal_slope(mach_a)  # raises its own error for these
        return np.interp(mach_a, self._grid, self._slope), np.interp(mach_a, self._grid, self._x_cp)

    def exact_normal_force(
        self, mach: np.ndarray, alpha_t: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]:
        """`normal_force` evaluated at `(mach, alpha_t)` itself, no table."""
        return normal_force_at_alpha(self._geometry, mach, alpha_t, self._alpha_model)

    def normal_force(self, mach: np.ndarray, alpha_t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """`(C_N, x_cp)` at the total angle of attack `alpha_t` in `[0, pi]` (5.2 of the alpha-drag
        architecture): four `np.interp` of the Mach curves and the analytic alpha dependence."""
        mach_a = np.asarray(mach, dtype=float)
        alpha_a = np.asarray(alpha_t, dtype=float)
        if not (np.all(mach_a >= 0.0) and np.all(mach_a <= MAX_MACH)):  # also NaN
            return self.exact_normal_force(mach_a, alpha_a)  # raises its own error for these
        grid = self._grid
        return combine_normal_force(
            self._alpha_model,
            mach_a,
            alpha_a,
            np.interp(mach_a, grid, self._s0),
            np.interp(mach_a, grid, self._s1),
            np.interp(mach_a, grid, self._s2),
            np.interp(mach_a, grid, self._x_fin),
        )

    def normal_force_float(self, mach: np.ndarray, alpha_t: float) -> tuple[float, float]:
        """`normal_force` for one sample (`mach` of shape `(1,)`) and a Python-float angle, on
        scalar math (the fast planar step calls it per stage). Equal to `normal_force` to rounding;
        the Mach interpolation is the same linear one."""
        mach_f = mach.item()
        if not (0.0 <= mach_f <= MAX_MACH):  # also NaN
            c_n, x_cp = self.normal_force(mach, np.array([alpha_t]))
            return c_n.item(), x_cp.item()
        position = mach_f * self._cells_per_mach
        cell = min(int(position), TABLE_POINTS - 2)
        frac = position - cell
        s0, s1, s2, x_fin = (
            values[cell] + frac * (values[cell + 1] - values[cell]) for values in self._lists
        )
        return combine_normal_force_float(self._alpha_model, mach_f, alpha_t, s0, s1, s2, x_fin)


class NormalForceTable(pydantic.BaseModel):
    """Columns of equal length; `mach` strictly increasing."""

    model_config = pydantic.ConfigDict(frozen=True, extra="forbid")

    mach: tuple[float, ...] = pydantic.Field(min_length=2)
    c_n_alpha: tuple[float, ...]  # per rad
    x_cp_m: tuple[float, ...]  # aft of the nose tip

    @pydantic.model_validator(mode="after")
    def _columns_match(self) -> NormalForceTable:
        if not len(self.mach) == len(self.c_n_alpha) == len(self.x_cp_m):
            raise ValueError("mach, c_n_alpha and x_cp_m must have the same length")
        if any(b <= a for a, b in zip(self.mach, self.mach[1:], strict=False)):
            raise ValueError("mach must be strictly increasing")
        if self.mach[0] < 0.0:
            raise ValueError("mach must not be negative")
        return self


class TableLiftingAero:
    """Normal-force slope and centre of pressure from a user table."""

    def __init__(self, table: NormalForceTable) -> None:
        self._mach = np.array(table.mach)
        self._c_n_alpha = np.array(table.c_n_alpha)
        self._x_cp = np.array(table.x_cp_m)

    def normal_slope(self, mach: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        mach_a = np.asarray(mach, dtype=float)
        low, high = self._mach[0], self._mach[-1]
        if np.any((mach_a < low) | (mach_a > high)):
            raise ModelError(
                f"normal-force table covers Ma {low:g}..{high:g}; asked for "
                f"Ma {mach_a.min():g}..{mach_a.max():g}. Extend the table."
            )
        return (
            np.interp(mach_a, self._mach, self._c_n_alpha),
            np.interp(mach_a, self._mach, self._x_cp),
        )

    def normal_force(self, mach: np.ndarray, alpha_t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """`C_N = c_n_alpha(Ma) alpha_t`, `x_cp(Ma)`: a table defines a slope only."""
        slope, x_cp = self.normal_slope(mach)
        return slope * np.asarray(alpha_t, dtype=float), x_cp
