"""QA: the tri-state `ekf.baro_bias_state` through TOML and model dump."""

from __future__ import annotations

import tomllib

import pytest

from rocket_physics.config.avionics import EkfSpec


def test_toml_values() -> None:
    assert tomllib.loads("[ekf]\n")["ekf"] == {}
    assert EkfSpec.model_validate({}).baro_bias_state is None
    assert EkfSpec.model_validate(tomllib.loads("baro_bias_state = false")).baro_bias_state is False
    assert EkfSpec.model_validate(tomllib.loads("baro_bias_state = true")).baro_bias_state is True


def test_roundtrip_none() -> None:
    spec = EkfSpec()
    again = EkfSpec.model_validate(spec.model_dump())
    assert again.baro_bias_state is None
    assert EkfSpec.model_validate_json(spec.model_dump_json()).baro_bias_state is None


# pydantic lax mode accepts "yes" as True (pre-existing for all bool flags)
@pytest.mark.parametrize("bad", [2, "none"])
def test_rejects_junk(bad) -> None:
    with pytest.raises(Exception):
        EkfSpec.model_validate({"baro_bias_state": bad})
