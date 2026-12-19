"""SimulationResult: trajectory, events, metrics, config_echo, provenance (§5.2).

Seam: constructing a SimulationResult from the pieces built in earlier slices and reading the
whole thing back through to_dict() — the nested Trajectory/EventLog/Provenance must each
serialise, not just the outer container.
"""

import json

import numpy as np

from rocket_physics.types.results import Landing, Provenance, SimulationResult
from rocket_physics.types.state import point_state
from rocket_physics.types.trajectory import Event, EventLog, Trajectory


def _make_result() -> SimulationResult:
    layout = point_state()
    t = np.linspace(0.0, 10.0, 3)
    y = np.zeros((1, 3, layout.n_state))
    trajectory = Trajectory(t=t, y=y, layout=layout)
    events = EventLog(events=(Event(time=9.9, index=0, kind="apogee"),))
    provenance = Provenance(
        package_version="0.1.0",
        git_describe="v0.1.0",
        schema_version=1,
        seed=7,
        model_selection={"gravity": "constant"},
        integrator_name="rk4",
        step_size=0.01,
    )
    return SimulationResult(
        trajectory=trajectory,
        events=events,
        metrics={"apogee": 1234.5, "apogee_time": 9.9},
        config_echo={"rocket": {"dry_mass": 1.0}},
        provenance=provenance,
    )


def test_two_equal_simulation_results_compare_equal_without_crashing() -> None:
    # Code review finding: SimulationResult's default __eq__ tuple-compares its fields, and
    # comparing two equal `trajectory` fields used to raise ValueError (fixed in Trajectory
    # itself) rather than ever reaching a bool here.
    assert _make_result() == _make_result()


def test_to_dict_is_fully_json_safe_including_nested_types() -> None:
    result = _make_result()
    payload = json.loads(json.dumps(result.to_dict()))
    assert payload["metrics"] == {"apogee": 1234.5, "apogee_time": 9.9}
    assert payload["config_echo"] == {"rocket": {"dry_mass": 1.0}}
    assert payload["trajectory"]["layout"]["kind"] == "point"
    assert payload["events"]["events"][0]["kind"] == "apogee"
    assert payload["provenance"]["seed"] == 7


def test_landings_are_per_member_and_none_where_not_landed() -> None:
    landing = Landing(time=8.0, north=1.0, east=2.0, ground_range=3.0, speed=33.0)
    base = _make_result()
    result = SimulationResult(
        trajectory=base.trajectory,
        events=base.events,
        metrics=base.metrics,
        config_echo=base.config_echo,
        provenance=base.provenance,
        apogee_agl=(58.7, 40.0),
        landings=(landing, None),
    )
    payload = json.loads(json.dumps(result.to_dict()))
    assert payload["apogee_agl"] == [58.7, 40.0]
    assert payload["landings"] == [landing.to_dict(), None]
