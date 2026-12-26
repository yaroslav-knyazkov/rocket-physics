"""`models/mass/properties.py` -- centre of mass and inertia tensor of the whole rocket as a
function of the integrated mass (architecture-dof-ekf.md section 4.5).

The propellant left follows from the mass state, so the centre of mass and the inertia agree with
whichever burn model integrates the mass (constant rate or thrust curve):

    m_p  = clip(m - m_dry, 0, m_p0)
    x_cg = (m_dry x_dry + m_p x_p) / (m_dry + m_p)
    I    = inertia_tensor(m_dry, m_p, I_dry, I_p, d = (x_p - x_dry) e_x)       (inertia.py)

`I_dry` is diagonal about the dry centre of mass (axisymmetric rocket, no products of inertia).
`x` is metres aft of the nose tip, the body x axis points to the nose, as everywhere else.

The propellant's own inertia `I_p` (about the propellant's centre of mass) comes from exactly one of
two sources (decision D3):

- `propellant_inertia`: the value at ignition, given by the user, scaled by `m_p / m_p0`;
- `grain`: a hollow cylinder of constant density that burns from the core outward (the ends and the
  outer wall are inhibited, so the length and the outer diameter stay fixed). The core diameter
  follows from the propellant mass left and the inertia is that of the remaining hollow cylinder.

The propellant centre of mass stays at `propellant_station`: the grain burns symmetrically.

Takes plain numbers (its own pydantic config), no import from `config/`.

Implements: eq:mass:cg-of-mass
Implements: eq:mass:inertia-of-mass
Implements: eq:mass:grain-inertia
"""

from __future__ import annotations

import math

import numpy as np
import pydantic

from rocket_physics.models.mass.inertia import reduced_mass


class PrincipalMoments(pydantic.BaseModel):
    """Principal moments (roll, pitch, yaw) about a centre of mass, kg m^2."""

    model_config = pydantic.ConfigDict(frozen=True, extra="forbid")

    roll: float = pydantic.Field(ge=0.0)
    pitch: float = pydantic.Field(ge=0.0)
    yaw: float = pydantic.Field(ge=0.0)


class GrainGeometry(pydantic.BaseModel):
    """A hollow cylindrical grain at ignition, metres."""

    model_config = pydantic.ConfigDict(frozen=True, extra="forbid")

    length_m: float = pydantic.Field(gt=0.0)
    outer_diameter_m: float = pydantic.Field(gt=0.0)
    core_diameter_m: float = pydantic.Field(ge=0.0)

    @pydantic.model_validator(mode="after")
    def _core_inside_outer_wall(self) -> GrainGeometry:
        if self.core_diameter_m >= self.outer_diameter_m:
            raise ValueError("grain core_diameter_m must be smaller than outer_diameter_m")
        return self


class MassPropertiesConfig(pydantic.BaseModel):
    model_config = pydantic.ConfigDict(frozen=True, extra="forbid")

    dry_mass_kg: float = pydantic.Field(gt=0.0)
    dry_cg_m: float = pydantic.Field(ge=0.0)
    dry_inertia: PrincipalMoments  # about the dry CG
    propellant_mass_kg: float = pydantic.Field(gt=0.0)
    propellant_station_m: float = pydantic.Field(ge=0.0)
    propellant_inertia: PrincipalMoments | None = None  # at ignition, about the propellant's CG
    grain: GrainGeometry | None = None

    @pydantic.model_validator(mode="after")
    def _exactly_one_inertia_source(self) -> MassPropertiesConfig:
        given = [self.propellant_inertia is not None, self.grain is not None]
        if sum(given) != 1:
            raise ValueError(
                "give exactly one propellant inertia source: `propellant_inertia` or `grain`"
            )
        return self


def hollow_cylinder_inertia(
    mass: np.ndarray, outer_radius: float, inner_radius: np.ndarray, length: float
) -> np.ndarray:
    """Principal moments `(roll, pitch, yaw)` of a hollow cylinder about its own centre, shape
    `mass.shape + (3,)`:  `I_x = m (R^2 + r^2) / 2`,  `I_y = I_z = m (3 (R^2 + r^2) + L^2) / 12`.

    Implements: eq:mass:grain-inertia
    """
    radii_squared = outer_radius**2 + inner_radius**2
    roll = mass * radii_squared / 2.0
    transverse = mass * (3.0 * radii_squared + length**2) / 12.0
    return np.stack([roll, transverse, transverse], axis=-1)


class MassProperties:
    """Stateless. `at(mass)` gives the centre-of-mass station and the inertia tensor."""

    def __init__(self, config: MassPropertiesConfig) -> None:
        self._m_dry = config.dry_mass_kg
        self._x_dry = config.dry_cg_m
        self._m_p0 = config.propellant_mass_kg
        self._x_p = config.propellant_station_m
        dry = config.dry_inertia
        self._i_dry = np.diag([dry.roll, dry.pitch, dry.yaw])
        self._grain = config.grain
        self._i_p0 = None
        if config.propellant_inertia is not None:
            p = config.propellant_inertia
            self._i_p0 = np.array([p.roll, p.pitch, p.yaw])

    def propellant_mass(self, mass: np.ndarray) -> np.ndarray:
        """`m_p = clip(m - m_dry, 0, m_p0)`."""
        return np.clip(np.asarray(mass, dtype=float) - self._m_dry, 0.0, self._m_p0)

    def centre_of_mass(self, mass: np.ndarray) -> np.ndarray:
        """`x_cg = (m_dry x_dry + m_p x_p) / (m_dry + m_p)`, aft of the nose tip.

        Implements: eq:mass:cg-of-mass
        """
        m_p = self.propellant_mass(mass)
        return (self._m_dry * self._x_dry + m_p * self._x_p) / (self._m_dry + m_p)

    def _propellant_moments(self, m_p: np.ndarray) -> np.ndarray:
        """`(roll, pitch, yaw)` of the propellant left about its own centre, `m_p.shape + (3,)`."""
        if self._grain is None:
            assert self._i_p0 is not None  # guaranteed by the config validator
            return (m_p / self._m_p0)[..., None] * self._i_p0
        grain = self._grain
        outer_r = grain.outer_diameter_m / 2.0
        core_r0 = grain.core_diameter_m / 2.0
        wall_area0 = math.pi * (outer_r**2 - core_r0**2)
        # Constant density: m_p = rho * pi (R^2 - r^2) L, rho from the load at ignition.
        density = self._m_p0 / (wall_area0 * grain.length_m)
        wall_area = m_p / (density * grain.length_m)
        core_r = np.sqrt(np.maximum(outer_r**2 - wall_area / math.pi, 0.0))
        return hollow_cylinder_inertia(m_p, outer_r, core_r, grain.length_m)

    def at(self, mass: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """`(x_cg, I)` for the mass state: shapes `mass.shape` and `mass.shape + (3, 3)`; the
        tensor is about the instantaneous centre of mass, body axes.

        Implements: eq:mass:inertia-of-mass
        """
        m_p = self.propellant_mass(mass)
        moments = self._propellant_moments(m_p)
        # `inertia_tensor` for parts whose axes are principal and whose centres lie on the body
        # axis (offset d = (dx, 0, 0)): the tensor is diagonal, `mu dx^2` is added to pitch and
        # yaw only. Written out because this runs at every right-hand-side call of a flight.
        shift = (
            np.asarray(reduced_mass(self._m_dry, m_p), dtype=float) * (self._x_p - self._x_dry) ** 2
        )
        inertia = np.zeros(m_p.shape + (3, 3))
        dry = np.diag(self._i_dry)
        inertia[..., 0, 0] = dry[0] + moments[..., 0]
        inertia[..., 1, 1] = dry[1] + moments[..., 1] + shift
        inertia[..., 2, 2] = dry[2] + moments[..., 2] + shift
        return self.centre_of_mass(mass), inertia

    def pitch_properties(self, mass: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """`(x_cg, I_yy)` exactly as `at` gives them, without building the tensor: a planar
        rocket reads only the pitch inertia, at every right-hand-side call."""
        mass = np.asarray(mass, dtype=float)
        m_p = np.minimum(np.maximum(mass - self._m_dry, 0.0), self._m_p0)  # = `propellant_mass`
        if self._grain is None:
            assert self._i_p0 is not None  # guaranteed by the config validator
            pitch_moment = (m_p / self._m_p0) * self._i_p0[1]
        else:
            pitch_moment = self._propellant_moments(m_p)[..., 1]
        shift = (
            np.asarray(reduced_mass(self._m_dry, m_p), dtype=float) * (self._x_p - self._x_dry) ** 2
        )
        x_cg = (self._m_dry * self._x_dry + m_p * self._x_p) / (self._m_dry + m_p)
        return x_cg, self._i_dry[1, 1] + pitch_moment + shift
