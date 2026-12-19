"""dynamics/select.py: `resolve_dynamics` -- the DOF-switch dispatcher (§16). Maps
`Scenario.dynamics` ("point"/"planar"/"6dof") to a `(layout, rhs_factory)` pair. This closes the
gap where `simulations/flight.py::run_flight_from_scenario` ignored `Scenario.dynamics` entirely
and always ran point-mass physics.

Seam under test: `resolve_dynamics(dynamics, *, d=...)`. Returning the "planar"/"6dof" factory
must never itself raise -- only *calling* that factory raises, since the `layout.kind` guard
lives inside the stub function (`rhs_planar.py`/`rhs_6dof.py`), not in `resolve_dynamics`.
"""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.dynamics.rhs_6dof import make_6dof_rhs
from rocket_physics.dynamics.rhs_planar import make_planar_rhs
from rocket_physics.dynamics.rhs_point import make_point_mass_rhs
from rocket_physics.dynamics.select import resolve_dynamics
from rocket_physics.errors import ModelError

G = 9.80665


def _point_rhs_kwargs():
    return dict(
        gravity_magnitude=lambda h: np.full_like(np.asarray(h, dtype=float), G),
        thrust=lambda t: 0.0,
        drag=lambda t, h, v: 0.0,
        mass_flow_rate=lambda t: 0.0,
    )


def test_point_dispatches_to_a_point_layout_and_the_existing_point_mass_factory() -> None:
    layout, factory = resolve_dynamics("point", d=3)

    assert layout.kind == "point"
    assert layout.d == 3
    assert factory is make_point_mass_rhs


def test_point_factory_behaves_identically_to_calling_make_point_mass_rhs_directly() -> None:
    layout, factory = resolve_dynamics("point", d=1)
    kwargs = _point_rhs_kwargs()

    dispatched_rhs = factory(layout, **kwargs)
    direct_rhs = make_point_mass_rhs(layout, **kwargs)

    y = np.array([[0.0, 20.0, 5.5]])  # h, V, mass
    np.testing.assert_array_equal(dispatched_rhs(0.0, y), direct_rhs(0.0, y))


def test_planar_dispatches_to_a_planar_layout_without_raising() -> None:
    layout, factory = resolve_dynamics("planar", d=3)

    assert layout.kind == "planar"
    assert factory is make_planar_rhs


def test_planar_factory_raises_model_error_only_when_called() -> None:
    layout, factory = resolve_dynamics("planar", d=3)

    with pytest.raises(ModelError):
        factory(layout)


def test_6dof_dispatches_to_a_6dof_layout_without_raising() -> None:
    layout, factory = resolve_dynamics("6dof", d=3)

    assert layout.kind == "6dof"
    assert factory is make_6dof_rhs


def test_6dof_factory_raises_model_error_only_when_called() -> None:
    layout, factory = resolve_dynamics("6dof", d=3)

    with pytest.raises(ModelError):
        factory(layout)
