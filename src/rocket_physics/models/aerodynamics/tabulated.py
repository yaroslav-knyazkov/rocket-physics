"""`models/aerodynamics/tabulated.py` -- shape-only `AeroModel` scaffold (§4.2 Seam 3, RP-016) for
coefficients held as a table (`aerodynamics.tex` §model:aerodynamics:cfd, lines 168-177). That
subsubsection explicitly defers the real decisions -- the data source, the table's dimensionality
per coefficient, the interpolation scheme, and the behaviour outside the table's support -- "as
decisions about data this report does not yet have" (line 177). This class is therefore
**provisional and minimal, not validated against any real data source** (none exists yet): it
interpolates `cx`/`cz` over `mach` alone with `np.interp`, ignoring `alpha_z` even when supplied,
and is not the general N-dimensional interpolator the full model will eventually need. `mach`
must be sorted ascending -- `np.interp`'s own requirement, unchecked here; an out-of-order table
is a config mistake this scaffold does not validate against.

Unused by M1 (§5.4.1 is zero-lift/zero-drag by construction); `controls` is accepted
(protocol-required) but unused.

Docs: dev/docs/latex/models/aerodynamics.tex (§8.1, RP-007); no `Implements:` line -- the real
interpolation scheme is still undecided.
"""

from __future__ import annotations

import numpy as np
import pydantic

from rocket_physics.models.protocols import AeroCoefficients, ControlState, FlowState


class TabulatedAeroConfig(pydantic.BaseModel):
    mach: list[float]
    alpha_z: list[float] | None = None
    cx: list[float]
    cz: list[float] | None = None


class TabulatedAero:
    """Provisional/minimal (see module docstring): `mach`-only `np.interp`, `alpha_z` ignored."""

    def __init__(self, config: TabulatedAeroConfig) -> None:
        self._config = config

    @property
    def drag_depends_on_mach(self) -> bool:
        """True unless every `cx` node is the same: `np.interp` holds the end values, so a table
        with one value everywhere is constant."""
        return len(set(self._config.cx)) > 1

    def coefficients(self, flow: FlowState, controls: ControlState) -> AeroCoefficients:
        del controls  # unused: nothing in this family is actuation-dependent yet
        mach = np.asarray(flow.mach, dtype=float)
        drag = np.interp(mach, self._config.mach, self._config.cx)
        if self._config.cz is None:
            lift = np.zeros_like(drag)
        else:
            lift = np.interp(mach, self._config.mach, self._config.cz)
        return AeroCoefficients(drag=drag, lift=lift)
