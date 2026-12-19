"""OptimizationResult: x_opt, objective, constraints, iterations, history,
inner: list[SimulationResult] | None (§5.2) — "history makes convergence inspectable rather than
a black box."

Seam: constructing an OptimizationResult (with and without inner SimulationResults) and reading
it back through to_dict().
"""

import json

import numpy as np

from rocket_physics.types.results import OptimizationResult, Provenance, SimulationResult
from rocket_physics.types.state import point_state
from rocket_physics.types.trajectory import EventLog, Trajectory


def _make_inner_result() -> SimulationResult:
    layout = point_state()
    t = np.linspace(0.0, 1.0, 2)
    y = np.zeros((1, 2, layout.n_state))
    return SimulationResult(
        trajectory=Trajectory(t=t, y=y, layout=layout),
        events=EventLog(),
        metrics={"apogee": 100.0},
        config_echo={},
        provenance=Provenance(
            package_version="0.1.0",
            git_describe="v0.1.0",
            schema_version=1,
            seed=1,
            model_selection={},
            integrator_name="rk4",
            step_size=0.01,
        ),
    )


def test_to_dict_without_inner_results_is_json_safe() -> None:
    result = OptimizationResult(
        x_opt=(0.3,),
        objective=100.0,
        constraints={"max_q_margin": 0.1},
        iterations=5,
        history=({"iteration": 0, "objective": 150.0}, {"iteration": 1, "objective": 100.0}),
        inner=None,
    )
    payload = json.loads(json.dumps(result.to_dict()))
    assert payload["x_opt"] == [0.3]
    assert payload["iterations"] == 5
    assert payload["inner"] is None


def test_to_dict_serialises_nested_inner_simulation_results() -> None:
    result = OptimizationResult(
        x_opt=(0.3,),
        objective=100.0,
        constraints={},
        iterations=1,
        history=(),
        inner=[_make_inner_result()],
    )
    payload = json.loads(json.dumps(result.to_dict()))
    assert len(payload["inner"]) == 1
    assert payload["inner"][0]["metrics"] == {"apogee": 100.0}
