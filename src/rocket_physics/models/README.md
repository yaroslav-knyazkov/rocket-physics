# Models

Model <-> LaTeX index table (§8.1 of `dev/docs/architecture-stage1.md`: naming is 1:1). Each
code package below is checked against its LaTeX counterpart by `tools/check_model_docs.py`
(RP-007); the `dev/docs/latex/models/*.tex` files themselves land with that same ticket.

| Family | Code | LaTeX | Tests | Trivial test adapter (this ticket) |
|---|---|---|---|---|
| Atmosphere | `models/atmosphere/` | `dev/docs/latex/models/atmosphere.tex` | `tests/unit/models/test_atmosphere_constant.py` | `constant.py` (constant density) |
| Gravity | `models/gravity/` | `dev/docs/latex/models/gravity.tex` | `tests/unit/models/test_gravity_constant.py`, `tests/unit/models/test_gravity_flat_earth_direction.py`, `tests/unit/models/test_gravity_composite.py` | `constant.py` (`ConstantGravityMagnitude`, constant magnitude), `flat_earth_direction.py` (`FlatEarthDirection`, fixed `-e_up`), `composite.py` (`CompositeGravity`, delegates both) |
| Aerodynamics | `models/aerodynamics/` | `dev/docs/latex/models/aerodynamics.tex` | `tests/unit/models/test_aerodynamics_linearized.py`, `tests/unit/models/test_aerodynamics_tabulated.py`, `tests/unit/models/test_aerodynamics_barrowman.py` | `linearized.py` (`LinearizedAero`, `C_Z = c_z_alpha*alpha`, `C_X = c_x0`), `tabulated.py` (`TabulatedAero`, shape-only `np.interp`-over-Mach scaffold) |
| Thrust | `models/thrust/` | `dev/docs/latex/models/thrust.tex` | `tests/unit/models/test_thrust_constant.py` | `constant.py` (constant thrust) |
| Mass | `models/mass/` | `dev/docs/latex/models/mass.tex` | `tests/unit/models/test_mass_linear_burn.py` | `linear_burn.py` (constant flow rate for the burn duration, RP-008) -- **not** in `register_builtin_adapters` (see below) |
| Wind | `models/wind/` | `dev/docs/latex/models/wind.tex` | `tests/unit/models/test_wind_zero.py` | `zero.py` (no wind) |

Actuation and sensors have no code package (the stub `models/actuation/` and `models/sensors/`
placeholders were deleted — none of this family was ever wired into `registry.py`); the LaTeX
pages (`dev/docs/latex/models/actuation.tex`, `.../sensors.tex`) still describe the physical
system's reserved families and the `ActuationModel`/`SensorModel` protocols in `protocols.py` and
`SensorSelection` in `config/selection.py` remain as forward-looking scaffolding, but recreating a
code package here is a from-scratch decision, not a resume of these stubs.

Every family has a `typing.Protocol` in `protocols.py` (Seam 3, §4.2) regardless of whether an
adapter exists for it yet. Gravity has two protocols, `GravityMagnitudeModel` and
`GravityDirectionModel` (§17) — composed by the caller via `gravity/composite.py::
CompositeGravity`, never registered as a combined family of its own. `registry.py` is the
`family -> {name -> ModelInfo}` catalogue: `register_builtin_adapters()` populates it with
exactly the seven adapters above (gravity counted as two, `gravity_magnitude` and
`gravity_direction`; aerodynamics counted as two, `linearized` and `tabulated`) — nothing is
auto-discovered by scanning the filesystem (§6.2).

Mass and aerodynamics had a protocol but no adapter after RP-006, even though M1 (RP-008) needs
mass depletion and drag: a "trivial/constant" shape did not fit either (a constant mass model
would mean no burn at all; a constant aero model would need to decide a drag coefficient that
round had no basis for). RP-008 resolved the mass half by building `mass/linear_burn.py` — not
registered in `register_builtin_adapters` (that function's own test locks the registry's set),
since `Motor` has no `ModelSelection` field for the mass family either (`simulations/flight.py`
builds the adapter directly from `Motor.propellant_mass`/`burn_time`, the same way it reads
thrust directly from `Motor.thrust_curve`). RP-016 built the aero half's adapters,
`aerodynamics/linearized.py` and `aerodynamics/tabulated.py` (both registered), plus
`aerodynamics/barrowman.py::barrowman_coefficients` — a **pure helper**, not an `AeroModel`
adapter and deliberately **not** registered (§22 D3): it has no adapter class, only a function
from `Rocket.geometry` to the `c_z_alpha`/`x_cp` that `linearized.py`'s config needs, so do not go
looking for an `("aerodynamics", "barrowman")` registry entry — it will never exist. None of this
is wired into an RHS yet: M1's own acceptance tests only ever exercise `D=0`, so `simulations/
flight.py` still hard-codes drag to zero rather than reading any aero adapter — `register_model`
(`api.py`, §6.2) is how a real aero adapter plugs in once wiring lands.

`aerodynamics/openrocket/` is likewise a **pure, un-registered source**, not an `AeroModel`: it
computes the drag build-up (`drag_buildup`) and the normal-force build-up from a `VehicleGeometry`,
and `tables.py` packages the results as the `TabulatedAeroConfig` / `LinearizedAeroConfig` the two
registered adapters already read, plus a `StabilityDiagnostics` for `x_cp`. There is no
`("aerodynamics", "openrocket")` registry entry and none is planned (same precedent as
`barrowman.py`).
