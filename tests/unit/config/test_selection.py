"""config/selection.py: ModelSelection — "names-only, resolved later against the model
registry" (RP-004's own text). Validation against real registered names is context-driven
(pydantic v2's `context=`) precisely so config/ (L0) never has to import models/ (L1, §4.1).
"""

import pytest

from rocket_physics.config.selection import (
    AeroSelection,
    AtmosphereSelection,
    GravityDirectionSelection,
    GravityMagnitudeSelection,
    GravitySelection,
    ModelSelection,
    SensorSelection,
    WindSelection,
)


def test_a_name_is_accepted_when_no_known_names_context_is_supplied() -> None:
    # "Resolved later" — without a registry to check against, any name is syntactically valid.
    selection = ModelSelection.model_validate({"family": "atmosphere", "name": "isa"})
    assert selection.name == "isa"


def test_a_known_name_is_accepted_when_a_context_is_supplied() -> None:
    selection = ModelSelection.model_validate(
        {"family": "atmosphere", "name": "isa"},
        context={"known_names": {"atmosphere": {"isa", "constant"}}},
    )
    assert selection.name == "isa"


def test_an_unknown_name_fails_at_validation_time_when_a_context_is_supplied() -> None:
    with pytest.raises(Exception, match="unknown"):
        ModelSelection.model_validate(
            {"family": "atmosphere", "name": "bogus"},
            context={"known_names": {"atmosphere": {"isa", "constant"}}},
        )


def test_an_unknown_name_in_a_different_family_does_not_affect_this_one() -> None:
    # The context is keyed per family — only this selection's own family's known-name set
    # applies, even if other families are present in the same context.
    selection = ModelSelection.model_validate(
        {"family": "wind", "name": "zero"},
        context={"known_names": {"atmosphere": {"isa"}}},  # "wind" absent -> unchecked
    )
    assert selection.name == "zero"


@pytest.mark.parametrize(
    ("cls", "expected_family"),
    [
        (AtmosphereSelection, "atmosphere"),
        (WindSelection, "wind"),
        (GravityMagnitudeSelection, "gravity_magnitude"),
        (GravityDirectionSelection, "gravity_direction"),
        (AeroSelection, "aerodynamics"),
        (SensorSelection, "sensors"),
    ],
)
def test_family_preset_subclasses_fix_their_own_family(cls: type, expected_family: str) -> None:
    selection = cls.model_validate({"name": "whatever"})
    assert selection.family == expected_family
    assert isinstance(selection, ModelSelection)


# -- GravitySelection: nested composite {magnitude, direction} (§17, D2 option A) --------------


def test_gravity_selection_is_a_nested_composite_of_magnitude_and_direction() -> None:
    selection = GravitySelection.model_validate(
        {
            "magnitude": {"name": "constant", "params": {"magnitude_m_s2": 9.80665}},
            "direction": {"name": "flat-earth"},
        }
    )
    assert selection.magnitude.family == "gravity_magnitude"
    assert selection.magnitude.name == "constant"
    assert selection.magnitude.params == {"magnitude_m_s2": 9.80665}
    assert selection.direction.family == "gravity_direction"
    assert selection.direction.name == "flat-earth"


def test_gravity_selection_round_trips_through_a_plain_dict() -> None:
    selection = GravitySelection.model_validate(
        {"magnitude": {"name": "constant"}, "direction": {"name": "flat-earth"}}
    )
    round_tripped = GravitySelection.model_validate(selection.model_dump())
    assert round_tripped == selection


def test_params_default_to_an_empty_dict_and_round_trip() -> None:
    selection = ModelSelection.model_validate({"family": "thrust", "name": "constant"})
    assert selection.params == {}
    round_tripped = ModelSelection.model_validate(selection.model_dump())
    assert round_tripped == selection


def test_params_accept_a_list_of_floats_and_round_trip_through_json() -> None:
    selection = ModelSelection.model_validate(
        {
            "family": "aerodynamics",
            "name": "tabulated",
            "params": {"mach": [0.1, 0.5], "cx": [0.3, 0.4]},
        }
    )
    assert selection.params["mach"] == [0.1, 0.5]
    assert ModelSelection.model_validate_json(selection.model_dump_json()) == selection


# -- list params must hold real, finite numbers (QA-RP033-3/4) -------------------------------


@pytest.mark.parametrize(
    "bad",
    [[True, False], [1.0, "2"], ["1.5"], [float("nan")], [1.0, float("inf")], [-float("inf")]],
)
def test_list_params_reject_bools_numeric_strings_and_non_finite_numbers(bad: list) -> None:
    with pytest.raises(ValueError):
        ModelSelection(family="f", name="n", params={"k": bad})


def test_list_params_accept_ints_and_floats_and_store_floats() -> None:
    stored = ModelSelection(family="f", name="n", params={"k": [1, 2.5]}).params["k"]
    assert stored == [1.0, 2.5]
    assert all(type(item) is float for item in stored)
