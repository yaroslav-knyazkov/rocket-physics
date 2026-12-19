# QA report — RP-020 `FlowReference` (wave 2, OpenRocket aero stage)

## Кратко (RU)

- Вердикт: **PASS**, дефектов не найдено (blocker/major/minor — 0).
- Проверены: формулы `reynolds`/`beta` (независимый ручной расчёт на своих числах, не из тестов разработчика), путь `ModelError` для `ConstantAtmosphere`, продакшн-путь через `IsaTroposphere` (вязкость сверена независимым вызовом `dynamic_viscosity`), векторизация (1D и 2D массивы Mach), слоирование импортов (только `errors`, `models.atmosphere.viscosity`, `models.protocols`, numpy/stdlib — без восходящих нарушений), объём коммита 9daf57f (только `flow.py`, его `__init__.py` ре-экспорт и тестовый файл).
- Полный прогон: `uv run pytest` — 510/510 passed; `tests/test_layering.py` — 47/47 passed; `tests/test_model_docs.py` — 20/20 passed; `ruff check` — clean; `ruff format --check` — clean (149 файлов).
- Единственное небольшое наблюдение (не дефект, не против спеки): если `altitude` передать массивом из нескольких элементов, `from_atmosphere`'s `float(state.density)` упадёт с `TypeError`, а не явным `ModelError` — но тип-хинт и докстринг дата-класса явно ограничивают `altitude`/поля `float` (один `FlowReference` = одна высота), так что это осознанное ограничение, а не пропуск.
- Рекомендация: принять RP-020 как есть, без доработок.

## Scope

`src/rocket_physics/models/aerodynamics/openrocket/flow.py` — `FlowReference` frozen dataclass.
Spec anchor: `dev/docs/architecture-openrocket-aero.md` §6.2, lines 486-520.
Commit under test: `9daf57f` ("RP-020: FlowReference (flow.py) -- Re(Ma), beta(Ma)").

`git show --stat 9daf57f` confirms only three files touched:
- `src/rocket_physics/models/aerodynamics/openrocket/__init__.py` (re-export of `FlowReference`)
- `src/rocket_physics/models/aerodynamics/openrocket/flow.py` (new module)
- `tests/unit/models/aerodynamics/test_openrocket_flow.py` (new test file)

No scope creep.

## 1. Formula correctness (independent hand-compute)

Used my own fixture values, deliberately different from the developer's tests
(`density=1.05, speed_of_sound=300.0, dynamic_viscosity=1.5e-5, reference_length=1.2`, vs.
the developer's `1.2/340.0/1.8e-5/0.5`), and my own Mach set `[0.5, 1.0, 2.0]` (task's suggested
set) rather than reusing `[0.3, 1.0, 2.0]`/`[0.0, 0.5, 1.0, 1.5, 2.0]` from the shipped tests.

```
re       : [12600000. 25200000. 50400000.]
exp_re   : [12600000. 25200000. 50400000.]   <- rho*(Ma*a)*L/mu, computed standalone in the QA script
re match : True

beta     : [0.8660254  0.         1.73205081]
exp_beta : [0.8660254  0.         1.73205081]  <- sqrt(|Ma^2-1|), computed standalone
beta match: True
```

Both formulas match §6.2's stated equations exactly: `Re = rho*(Ma*a)*L/mu`, `beta = sqrt(|Ma^2-1|)`.

## 2. `ModelError` path (own test case, not re-running the developer's)

Used `ConstantAtmosphere(density_kg_m3=0.9)` at `altitude=5000.0, reference_length=1.0` — all
values distinct from the shipped test (`density_kg_m3=1.2, altitude=0.0, reference_length=2.5`):

```
OK: raised ModelError: FlowReference.from_atmosphere requires an AtmosphereModel that fills
ambient_temperature and speed_of_sound (e.g. the ISA tier); got an adapter (ConstantAtmosphere)
that left one or both as None.
```

Confirmed: `ModelError` specifically (not a generic exception, not a silent `NaN`). Traced the
root cause in `models/atmosphere/constant.py`: `ConstantAtmosphere.state()` only sets `density`;
`ambient_temperature`/`speed_of_sound` default to Python `None` in `AtmosphereState`
(`models/protocols.py`), which `from_atmosphere`'s guard clause catches before calling
`dynamic_viscosity`.

## 3. Production path (own altitude, independent viscosity cross-check)

Used `altitude=3000.0, reference_length=4.0` (the developer's tests use `0.0` and `11000.0`).
Independently called `IsaTroposphere.state(3000.0)` and `dynamic_viscosity(temperature)` myself,
outside `FlowReference`, and compared:

```
flow.dynamic_viscosity : 1.6936404972205745e-05
independent mu         : 1.6936404972205745e-05
match: True
flow.density == state.density: True
flow.speed_of_sound == state.speed_of_sound: True
```

Exact match (not approximate — same float value), confirming `from_atmosphere` is a thin,
faithful composition of `IsaTroposphere.state()` + `dynamic_viscosity()`, with no silent
transformation in between.

## 4. Vectorization

1D array `[0.5, 1.0, 2.0]` → shape `(3,)` out, confirmed above. Additionally tried a 2D array
(ensemble-like shape) `[[0.5, 1.0], [1.5, 2.0]]`:

```
re2d shape: (2, 2) beta2d shape: (2, 2) input shape: (2, 2)
```

Shape is preserved for arbitrary input shape (`np.asarray` + elementwise ops), matching the
project's array convention (shape-preserving, not flattening/broadcasting-to-1D).

Also checked scalar-float input: `reynolds(1.0)` / `beta(1.0)` return `numpy.float64` scalars
(not 0-d arrays wrapped oddly) — consistent with existing project style elsewhere.

## 5. Layering

`grep -n "^import\|^from"` on `flow.py`:

```
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from rocket_physics.errors import ModelError
from rocket_physics.models.atmosphere.viscosity import dynamic_viscosity
from rocket_physics.models.protocols import AtmosphereModel
```

Only `rocket_physics.errors` (cross-cutting, layer -1), two sideways L1-to-L1 imports under
`models.*` (`atmosphere.viscosity`, `protocols`), plus stdlib/numpy. No upward-layering
violation. `config.geometry` is not imported at all (module docstring's "if at all" caveat is
moot here).

`uv run pytest tests/test_layering.py -q` → **47 passed**.

The package `__init__.py` re-exports `FlowReference` alongside the existing `shapes.py` names,
consistent with the "re-export exactly what each module owns" convention stated in its own
docstring.

## 6. Regression

Run independently (not re-trusting the commit message's claimed numbers):

| Check | Result |
|---|---|
| `uv run pytest` | **510 passed** (matches commit message's claimed 510/510) |
| `uv run pytest tests/test_layering.py` | 47 passed |
| `uv run pytest tests/test_model_docs.py` | 20 passed |
| `uv run ruff check .` | All checks passed! |
| `uv run ruff format --check .` | 149 files already formatted |

## 7. Observation (not a defect)

If `from_atmosphere` is called with a multi-element `altitude` array, `float(state.density)`
inside the constructor would raise a plain `TypeError` rather than a `ModelError`. This is
outside the acceptance criteria: the dataclass's own docstring and type hints (`altitude: float`,
all four fields plain `float`) state by design that one `FlowReference` pins exactly one
altitude — not a case this ticket is asked to guard against. Flagging only for the record in
case a later ticket's caller passes an array altitude by mistake; **not filed as a defect**.

## Verdict

**PASS.** 0 blocker, 0 major, 0 minor defects. Formulas, `ModelError` failure mode, production
path, vectorization, layering and full regression all independently confirmed. Ticket is ready
to merge as the foundation for the next 7 wave-2 tickets.
