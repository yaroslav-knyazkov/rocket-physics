## Кратко (RU)

Заметки для RP-028 (сборка) и RP-031 (сверка с MATLAB) о том, как звать
`normal_force_coefficients` и что она делает на `Ma>=1`. Главное решение: формула (3.40) принята
как валидная ровно до `Ma<=1.0` включительно (`beta=sqrt(1-Ma**2)` при `Ma=1` даёт `0`, число
конечное) и **падает `ModelError`** при `Ma>1.0` строго — не зажимает, не возвращает NaN. Если
вызывающему нужны lift/CP-диагностики на сетке со сверхзвуковыми точками, он должен звать эту
функцию только на дозвуковом подмножестве сетки. Второе решение: `X_t` в формуле ЦД пера (3.34) —
это `fins.sweep_length` напрямую (алгебраически сведено к классической формуле Барроумена,
проверено тестом). `barrowman.py` не импортирован и не тронут.

---

Notes for whoever implements RP-028 (drag+lift assembly) and RP-031 (cross-check fixtures
against the user's own MATLAB scripts), consuming `models/aerodynamics/openrocket/
normal_force.py`'s `normal_force_coefficients`.

### Calling it

```python
from rocket_physics.models.aerodynamics.openrocket.normal_force import normal_force_coefficients

breakdown = normal_force_coefficients(geometry, mach)  # geometry: VehicleGeometry, mach: np.ndarray
breakdown.c_z_alpha   # np.ndarray, same shape as mach -- (3.29)'s total slope
breakdown.x_cp        # np.ndarray, same shape as mach -- (3.29)'s slope-weighted mean station
breakdown.components  # tuple[ComponentNormalForce, ...] -- one per body component present
                       # ("nose", "forward_tube", "mid_transition"/"aft_tube"/"tail_transition"
                       # if present) plus one named "fins". Each has its own .slope/.station
                       # arrays (same shape as mach) -- this is what RP-031's per-component
                       # cross-check against the MATLAB scripts' CN_N/CN_T/CN_TT/CN_alpha_F_rad
                       # printouts should read, not just the two totals.
```

A pure function of its two arguments (same convention `transition_pressure_cd`/`base_cd` use):
no side effects, no mutation of `geometry`.

### The Ma>=1 judgment call -- read this before feeding it a Mach grid with supersonic points

(3.40)'s single-fin slope has `beta = sqrt(1 - Ma**2)` inside the radical. Read completely
literally that is only real for `Ma <= 1`. This module draws the line at the exact mathematical
boundary, **not** the looser "Ma>=1" phrasing the ticket itself used:

- `Ma == 1.0` is **accepted**: `beta = 0.0` exactly, and (3.40) evaluates to a perfectly finite
  number (the radical's argument becomes `0`, not a division or sqrt of a negative). There is no
  singularity at Ma=1 for this particular formula (unlike, say, `stagnation_cd`'s own Ma=1 kink
  elsewhere in this stage).
- `Ma > 1.0` (strictly) **raises `ModelError`**, for the whole call, not just the offending
  elements. Rationale: the subsonic-only derivation (3.37)-(3.40) genuinely does not apply above
  Ma=1, and this ticket's scope explicitly excludes the supersonic fin `C_Na` extension
  (thesis 3.41-3.49, Extension 6) that *would* apply there -- there is no fallback formula in
  this module to reach for instead. Silently clamping `beta` to `0` for all `Ma>1`, or returning
  NaN for just the bad elements, would hand a caller a number that looks plausible (finite,
  right order of magnitude) but has no derivation behind it. Raising is the "fail loudly instead
  of propagating wrong physics" convention this stage already uses elsewhere (`base.py`'s
  `base_cd`/`base_step_cd`, `FlowReference.from_atmosphere`).

**Consequence for RP-028/RP-031**: if your Mach grid includes any point strictly above `Ma=1.0`,
you cannot call `normal_force_coefficients` on the whole grid array in one shot -- it will raise
for the entire call, not just skip the bad points. Split the grid into its subsonic
(`mach <= 1.0`) subset, call this function on that subset only, and decide for yourselves what
(if anything) to report for the supersonic points (e.g. "no lift/CP diagnostic available above
Ma=1" is a legitimate answer, matching this stage's own §8.2(a) framing that these numbers are
diagnostic-only right now, consumed by nothing in the force path yet).

If this proves too awkward in practice for RP-028's own Mach-grid plumbing, that is a real
`decision_required` to raise with the architect -- options would be: (a) keep the raise and have
RP-028 pre-filter its grid (what this ticket assumes), (b) change this module to return a masked/
NaN-filled array for `Ma>1` instead of raising (a real behavior change, needs sign-off, not a
unilateral fix), (c) extend scope to implement the supersonic fin `C_Na` after all (a much bigger
ticket). This ticket picked (a) as the only option it could make unilaterally without changing
scope or adding a judgment call bigger than "which exception to raise."

### `X_t` in the fin-CP formula (3.34)

The ticket text called `X_t` "the midchord sweep distance from the fin's own leading-edge root"
without pinning down whether that means `fins.sweep_length` directly or something derived from
`midchord_sweep_angle`/`semispan`. Resolved by algebra, not guesswork: expanding Barrowman's own
classical closed-form fin-CP formula,

```
X_classical = X_r*(Cr+2*Ct)/(3*(Cr+Ct)) + (1/6)*[Cr+Ct - Cr*Ct/(Cr+Ct)]
```

the bracketed second term expands to exactly `(1/6)*(Cr**2+Ct**2+Cr*Ct)/(Cr+Ct)` -- bit-for-bit
(3.34)'s own second term. That forces `X_t == X_r`, the classical sweep distance from the fin's
root leading edge to the point on the root-chord line directly below the tip leading edge --
which is exactly `config/geometry.py`'s own `FinSet.sweep_length` field, already present, no new
derived property needed. `_fin_cp_offset`'s docstring in `normal_force.py` restates this; this
module's own test file (`test_fin_cp_reduces_to_the_classical_barrowman_closed_form`) checks the
algebraic identity directly, independent of any specific numeric fixture.

`midchord_sweep_angle` (Gamma_c) is used elsewhere in this module (the fin *slope* formula,
3.40), but not in the CP formula (3.34) -- the two are genuinely separate quantities, don't
conflate them if extending this module later.

### Degenerate transitions and body tubes

A transition with `fore_diameter == aft_diameter` (schema-legal, not forbidden the way
`transitions.py`'s drag route rejects it) and a plain body tube both get `slope == 0.0` exactly
and a `station` placeholder of `start + length/2.0` (the component's own midpoint). This is not
an arbitrary filler: it is the exact limit (3.28)'s general station formula converges to as the
two diameters of a transition approach each other (verified in this module's own test file,
`test_transition_station_converges_to_the_midpoint_as_diameters_converge`). Since the slope is
exactly zero for these components, the station value never affects `x_cp` (zero weight in the
(3.29) weighted average) -- it is filled in only so no `0/0` NaN ever appears in a returned
array.

### What this module does NOT do (restated once more for RP-028/RP-031's own scoping)

No `sin(alpha)/alpha` factor, no Galejs body lift, no supersonic fin `C_Na`, no fin-CP Mach
shift above `Ma~=0.5` (3.35/3.36) -- all explicitly out of scope per the architecture doc §8 and
left for a later stage (M2, or a follow-on backlog item per the proposal doc's own §13 note on
the fin-CP Mach shift specifically). Every number this module returns is a function of Mach
alone, never of angle of attack.

### `barrowman.py`

Not imported, not modified, not read for its formulas (its fin-slope parameterization -- an
`l_m`-based form -- is not algebraically identical to (3.40)'s `s`/`A_fin`/`Gamma_c` form in
general; re-deriving fresh per the ticket's own instruction avoided needing to reconcile the
two). Nothing in `src/` calls `barrowman.py` before or after this ticket.
