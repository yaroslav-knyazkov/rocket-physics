"""`ConfigModel`: the shared base every `config/` aggregate inherits, so "validation failures
raise `ConfigError` wrapping pydantic's message" (RP-004) is implemented once, not per aggregate.

Internal to `config/` (leading underscore): nothing outside this package imports it directly —
each aggregate re-exports the behaviour through its own `validate()`/`model_validate()`.
"""

from __future__ import annotations

from typing import Any, ClassVar

import pydantic

from rocket_physics.config._migration_hints import missing_field_hints
from rocket_physics.errors import ConfigError


class ConfigModel(pydantic.BaseModel):
    #: A subclass sets this True to refuse keys it does not know (a typo like `noise` for
    #: `noise_std` would otherwise be dropped without a word).
    refuses_unknown_keys: ClassVar[bool] = False

    @pydantic.model_validator(mode="before")
    @classmethod
    def _refuse_unknown_keys(cls, data: Any) -> Any:
        if cls.refuses_unknown_keys and isinstance(data, dict):
            unknown = sorted(str(key) for key in set(data) - set(cls.model_fields))
            if unknown:
                raise ValueError(
                    f"unknown key(s) {unknown} in {cls.__name__}; "
                    f"allowed keys: {sorted(cls.model_fields)}"
                )
        return data

    @classmethod
    def validate(cls, data: Any, *, context: dict[str, Any] | None = None) -> ConfigModel:
        """Like `model_validate`, except a `pydantic.ValidationError` is re-raised as a
        `ConfigError` — callers outside `config/` catch one declared error type, not a
        pydantic-specific one."""
        try:
            return cls.model_validate(data, context=context)
        except pydantic.ValidationError as exc:
            hints = missing_field_hints(exc)
            message = "\n".join([str(exc), "", "How to fix:", *hints]) if hints else str(exc)
            raise ConfigError(message) from exc
