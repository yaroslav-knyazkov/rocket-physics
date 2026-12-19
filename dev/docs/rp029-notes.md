## Кратко (RU)

Заметки для RP-030 (статическая маржа / `metrics/stability.py`) о том, что RP-029 построил.
Главное: `models/mass/centre_of_mass.py::CentreOfMass` — чистый, незарегистрированный L1-хелпер
(как `aerodynamics/barrowman.py`): `station(t)` считает `x_m(t)` из mass.tex (`\S model:mass:cm`),
`propellant_mass(t)` — линейный спад, производная которого обязана совпадать с
`LinearBurnMass.flow_rate(t)` (проверено тестом на конечных разностях). `x_p` — **константа** в
этом этапе (нет модели горения зерна), берётся из нового обязательного поля `Motor.
propellant_station`. `\label{eq:mass:cm}` в `mass.tex` **ещё не существует** — только секционная
метка `\label{model:mass:cm}` — так что в докстринге `CentreOfMass` нет строки `Implements:`;
если RP-032 добавит метку уравнению, стоит сразу добавить и `Implements: eq:mass:cm` сюда.
`Motor.cg_offset` не тронут и не переиспользован — его смысл остаётся неопределённым, это
отдельная (нерешённая) задача, не эта.

---

Notes for whoever implements RP-030 (static margin / `metrics/stability.py`), which is expected
to consume `CentreOfMass`.

### What RP-029 built

- `src/rocket_physics/models/mass/centre_of_mass.py`:
  - `CentreOfMassConfig` (plain `pydantic.BaseModel`, same shape as `LinearBurnMassConfig`):
    `inert_mass_kg` (= `Rocket.dry_mass`), `inert_station_m` (= `Rocket.cg_dry`),
    `propellant_mass_kg` (= `Motor.propellant_mass`), `propellant_station_m` (= new
    `Motor.propellant_station`), `burn_time_s` (= `Motor.burn_time`).
  - `CentreOfMass` (stateless class, constructed once from the config):
    - `station(t: np.ndarray) -> np.ndarray` — mass.tex's `x_m(t)`:
      `(m_s*x_s + m_prop(t)*x_p) / (m_s + m_prop(t))`.
    - `propellant_mass(t: np.ndarray) -> np.ndarray` — `m_prop(0)*(1 - t/burn_time)`, clamped to
      `[0, m_prop(0)]`. Full load before ignition (`t < 0`), zero at/after burnout
      (`t >= burn_time`).
  - **Not registered anywhere** — no `protocols.py` change, no `models/registry.py` entry. If
    `metrics/stability.py` needs an instance, build it directly from `Rocket`/`Motor` fields the
    same way `simulations/flight.py` builds `LinearBurnMass` directly (see that module's own
    `register_builtin_adapters` docstring for the precedent/rationale on why this family skips
    the registry).

- `src/rocket_physics/config/motor.py`: new required field `Motor.propellant_station: float =
  pydantic.Field(ge=0.0)` — "aft of the nose tip", same convention as `FinSet.station`
  (`config/geometry.py`). **Do not confuse with `Motor.cg_offset`** — two separate fields, only
  one (this new one) has a defined meaning so far. `cg_offset`'s meaning is still unresolved
  future work, not RP-029's or RP-030's job to invent.

- `tests/data/demo_rocket.toml`: `[motor]` now has `propellant_station = 0.7` (consistent with
  the fixture's `rocket.cg_dry = 0.6`, `rocket.length = 1.2` — motor sits aft, plausible but
  invented, same as every other number in that fixture).

### What RP-029 deliberately did NOT build (RP-030's scope, not re-litigated here)

- **No `\label{eq:mass:cm}` in `mass.tex`.** Confirmed via `uv run pytest
  tests/test_model_docs.py` before starting: only `\label{model:mass:cm}` (the subsection label)
  exists; the `x_m(t)` equation itself has no label. `CentreOfMass`'s docstring therefore has no
  `Implements:` line. If a later ticket (the architecture doc suggests RP-032) adds that label,
  add `Implements: eq:mass:cm` to the class docstring at the same time — do not add it
  speculatively now, `test_model_docs.py` would have no label to cross-check against yet anyway.
- **No moving `x_p(t)`.** mass.tex's formula allows a time-varying propellant station in
  principle (grain burn-front shifting the propellant's own CG), but nothing in `config/motor.py`
  describes grain geometry, so `station()`'s `x_p` is a fixed scalar. A moving-station tier is
  additive future work, not a gap in this ticket.
- **No static margin / `metrics/stability.py`.** That is RP-030 entirely. `CentreOfMass.station`
  is the moment-arm input that computation needs; this ticket stops at producing `x_m(t)`.
- **`mass.tex` itself is untouched.** The architecture spec wants a sentence added there stating
  the "`x_p` constant in this stage" restriction — that is explicitly a `.tex` edit for a
  documentation-track ticket (RP-032 per the plan), not this one.

### Test convention worth reusing

The mandatory flow-rate-agreement test (`-d/dt propellant_mass(t) == LinearBurnMass.flow_rate(t)`)
uses a central finite difference on a grid that **avoids the two kinks at `t=0` and
`t=burn_time`** (a central difference straddling a kink mixes both sides' slopes and is
meaningless there). Tolerance: `rtol=ANALYTIC.rtol, atol=FLOAT_EPSILON.atol` from
`tests/tolerances.py` — the same combo `tests/properties/test_integrator.py` already uses for
"two things that should agree near-exactly, not just approximately" comparisons. This is valid
here specifically because `propellant_mass(t)` is exactly piecewise-linear away from the kinks,
so central differencing carries zero truncation error, only floating-point slop. If RP-030 adds
its own finite-difference check (e.g. differentiating static margin), the same pattern applies:
pick an `h` and a grid that avoids any true kink/discontinuity, and reuse `ANALYTIC`/
`FLOAT_EPSILON` rather than inventing a new tolerance constant for "two adapters should agree
almost exactly."
