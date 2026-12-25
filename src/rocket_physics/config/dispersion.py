"""`Dispersion`: which scenario numbers vary in a Monte Carlo study, and how.

`fields` maps a dotted path into the scenario to one distribution, written
`{distribution: [parameters]}`:

    [dispersion.fields]
    "rocket.dry_mass" = { normal = [5.0, 0.1] }                  # mean, sigma (kg)
    "site.rail_elevation" = { uniform = [83.0, 87.0] }           # low, high (deg)
    "motor.thrust_curve.F" = { scale_normal = [0.03] }           # thrust x (1 + 3 % N(0,1))
    "recovery.parachutes.0.drag_coefficient" = { scale_normal = [0.1] }

`normal` and `uniform` give the new value. `scale_normal` multiplies the nominal value by
`1 + sigma * N(0, 1)`; it is the only form for a list (a thrust curve), which is scaled as a whole
by one factor per sample. A path walks the scenario as written: keys of a table, and the index of
a list (`recovery.parachutes.0`).

Mass fields are not coupled by the code. The flight starts at `rocket.dry_mass +
motor.propellant_mass`, and `motor.propellant_mass` also sets the mass flow rate, so varying either
one stays consistent. Varying `motor.thrust_curve.F` changes the impulse but not the propellant
mass (the specific impulse varies instead). Fields that must agree with each other (the burn time
with the thrust curve, the reference area with the geometry) cannot be varied and are refused.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from copy import deepcopy
from dataclasses import dataclass
from typing import Any

import numpy as np
import pydantic

from rocket_physics.config._base import ConfigModel
from rocket_physics.errors import ConfigError


@dataclass(frozen=True)
class _Distribution:
    parameters: tuple[str, ...]  # names, for the error messages
    relative: bool  # True: the draw is a factor on the nominal value
    draw: Callable[[np.random.Generator, list[float]], float]
    check: Callable[[list[float]], str | None]  # the problem with the parameters, if any


def _normal_problem(p: list[float]) -> str | None:
    return None if p[1] >= 0.0 else "sigma must not be negative"


def _uniform_problem(p: list[float]) -> str | None:
    return None if p[0] < p[1] else "low must be below high"


def _scale_normal_problem(p: list[float]) -> str | None:
    return None if p[0] >= 0.0 else "sigma must not be negative"


DISTRIBUTIONS: dict[str, _Distribution] = {
    "normal": _Distribution(
        ("mean", "sigma"), False, lambda g, p: g.normal(p[0], p[1]), _normal_problem
    ),
    "uniform": _Distribution(
        ("low", "high"), False, lambda g, p: g.uniform(p[0], p[1]), _uniform_problem
    ),
    "scale_normal": _Distribution(
        ("sigma",), True, lambda g, p: 1.0 + g.normal(0.0, p[0]), _scale_normal_problem
    ),
}

# Paths that other fields depend on: varying one alone makes the scenario contradict itself.
_TIED = {
    "motor.burn_time": "it is tied to the thrust curve; vary motor.thrust_curve.F or "
    "motor.propellant_mass",
    "motor.thrust_curve.t": "it is tied to motor.burn_time; vary motor.thrust_curve.F instead",
    "rocket.reference_area": "it is derived from rocket.geometry",
    "rocket.reference_diameter": "it is derived from rocket.geometry",
    "rocket.length": "it is derived from rocket.geometry",
    "rocket.geometry": "the reference area, diameter and length are derived from it",
    "seed": "the seed is what makes the study reproducible",
}


class Dispersion(ConfigModel):
    fields: dict[str, dict[str, list[float]]] = {}

    @pydantic.field_validator("fields")
    @classmethod
    def _each_field_has_one_valid_distribution(
        cls, fields: dict[str, dict[str, list[float]]]
    ) -> dict[str, dict[str, list[float]]]:
        for path, spec in fields.items():
            if len(spec) != 1:
                raise ValueError(f"{path}: give exactly one distribution, got {sorted(spec)}")
            ((name, parameters),) = spec.items()
            if name not in DISTRIBUTIONS:
                raise ValueError(
                    f"{path}: unknown distribution {name!r}; known: {sorted(DISTRIBUTIONS)}"
                )
            kind = DISTRIBUTIONS[name]
            if len(parameters) != len(kind.parameters):
                raise ValueError(f"{path}: {name} takes {list(kind.parameters)}, got {parameters}")
            if not all(math.isfinite(x) for x in parameters):
                raise ValueError(
                    f"{path}: the parameters of {name} must be finite, got {parameters}"
                )
            if (problem := kind.check(parameters)) is not None:
                raise ValueError(f"{path}: {name}: {problem}")
        return fields

    def check(self, nominal: Mapping[str, Any]) -> None:
        """Raise `ConfigError` unless every path leads to a number in `nominal` (the scenario as
        a plain dict) that its distribution can vary."""
        for path, spec in self.fields.items():
            for tied, reason in _TIED.items():
                if path == tied or path.startswith(tied + "."):
                    raise ConfigError(f"dispersion of {path} is not allowed: {reason}")
            value = _lookup(nominal, path)
            is_list = isinstance(value, list) and all(_is_number(x) for x in value)
            if not (_is_number(value) or is_list):
                raise ConfigError(
                    f"dispersion of {path}: the target must be a number or a list of numbers, "
                    f"it is {type(value).__name__}"
                )
            ((name, _),) = spec.items()
            if is_list and not DISTRIBUTIONS[name].relative:
                raise ConfigError(
                    f"dispersion of {path}: {path} is a list; use scale_normal, which scales "
                    f"the whole list by one factor"
                )

    def draw(self, rng: np.random.Generator) -> dict[str, float]:
        """One draw per field, in the order of `fields`: the new value, or the factor for a
        `scale_normal` field."""
        return {
            path: float(DISTRIBUTIONS[name].draw(rng, parameters))
            for path, spec in self.fields.items()
            for name, parameters in spec.items()
        }

    def apply(self, nominal: Mapping[str, Any], drawn: Mapping[str, float]) -> dict[str, Any]:
        """A copy of `nominal` with the draw put in."""
        varied = deepcopy(dict(nominal))
        for path, draw in drawn.items():
            ((name, _),) = self.fields[path].items()
            value = _lookup(varied, path)
            new: Any = draw
            if DISTRIBUTIONS[name].relative:  # a list scales as a whole
                new = (
                    (draw * np.asarray(value)).tolist() if isinstance(value, list) else draw * value
                )
            *parent, key = path.split(".")
            container: Any = _lookup(varied, ".".join(parent)) if parent else varied
            container[int(key) if isinstance(container, list) else key] = new
        return varied


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _lookup(nominal: Any, path: str) -> Any:
    """The item at a dotted path; `ConfigError` saying where the path stops."""
    item = nominal
    walked: list[str] = []
    for part in path.split("."):
        if isinstance(item, dict) and part in item:
            item = item[part]
        elif isinstance(item, list) and part.isdigit() and int(part) < len(item):
            item = item[int(part)]
        else:
            where = ".".join(walked) or "the scenario"
            options = (
                sorted(item)
                if isinstance(item, dict)
                else f"0..{len(item) - 1}"
                if isinstance(item, list)
                else "nothing"
            )
            raise ConfigError(f"dispersion of {path}: no {part!r} in {where} (has: {options})")
        walked.append(part)
    return item
