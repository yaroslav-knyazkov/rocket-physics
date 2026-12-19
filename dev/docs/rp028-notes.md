# RP-028 / RP-030 / RP-031 notes

## Decisions taken (small, within spec)

- `drag_buildup(geometry, flow, mach, *, burning=False, motor_exit_area=0.0)`: the spec signature
  has only `burning`, but geometry does not know the motor. The caller passes
  `Motor.nozzle_exit_area` as `motor_exit_area`; `burning=True` without it raises `ModelError`.
  The two table builders pass both through.
- `DragBreakdown` has one extra defaulted field `supersonic_shoulder_warning: bool`, so the flag
  that `transition_pressure_cd` returns is not silently dropped.
- `nose_pressure_cd` is referenced to the nose's own frontal area; `buildup._nose_pressure`
  rescales it by `(d_nose / d_ref)^2`. Tested on the flare vehicle. All other terms already
  arrive at `S_ref`.
- `DEFAULT_MACH_GRID` = 0.05..1.29 step 0.01 then 1.30..3.00 step 0.05 (not shape-dependent).
- `static_margin_history` takes any object with `station(t)` (a local Protocol), so `metrics/`
  imports nothing from `models/`. Bad `reference_diameter` raises `ConfigError`.
- Crosscheck oracle JSON: `flow` keys match `FlowReference.explicit` (`density`,
  `speed_of_sound`, `dynamic_viscosity`, `reference_length`); `reference_length: null` means
  "use the geometry's total length". `reference_diameter_m` is the diameter the ORACLE is
  referenced to (v3d: 0.08), the test rescales by `(d_oracle/d_geometry)^2`.
- `known_deltas` is applied per term (`rtol`), and the total gets a budget equal to the sum of
  `rtol * |our term|` over the listed deltas. v2d lists `base_step` with `rtol = 1.0` (absent in
  the oracle).
- Lift oracle files use `kind: "lift"` with `components` (nose, mid_transition, tail_transition,
  fins) and `c_z_alpha`. The LIFT vehicles' tube lengths and fin station are placeholders (they
  do not enter C_Z_alpha); said so in `vehicles.toml`.
- Barrowman equivalence test: `barrowman_coefficients`'s `fin_midchord_sweep_length` is the
  length of the midchord LINE (hypot(semispan, midchord sweep)), not the sweep distance.

## Spec slips found

- Ticket RP-031 quotes `(0.08/0.103)^2 = 0.60307`; the exact value is 0.603261. Test uses exact.
- Lift build-up raises `ModelError` for Ma > 1 (RP-027 design), so the stability diagnostics and
  linearized builder only work at subsonic Mach.

## LaTeX labels missing (for the LaTeX ticket) - `Implements:` lines omitted for these

- `eq:aero:static-margin` (`metrics/stability.py`; only `sec:analysis:metrics:static-margin`
  exists).
- The drag assembly (3.97) in `buildup.py`: no `eq:aero:...` label exists in `latex/` at all
  (no aerodynamics `eq:` labels). Same for the earlier component modules.
- `eq:mass:cm` (already noted in `centre_of_mass.py`).

## Total drag sanity (coasting, sea-level-ish flow: rho 1.1, a 340, mu 1.8e-5)

Vehicle v1d-like (haack nose 0.30, tube 1.32, d 0.08, 3 square fins, 2 rail buttons):

| Ma | 0.3 | 0.9 | 1.1 | 2.0 |
|---|---|---|---|---|
| CD coasting | 0.5256 | 0.6282 | 0.6637 | 0.5256 |
| CD burning (A_motor = 0.3 S_ref) | 0.4861 | 0.5606 | 0.5955 | 0.4881 |

Stepped (v2d-like): 0.4667 / 0.5483 / 0.5860 / 0.4793. Flare (v3d-like, S_ref at 0.103):
0.3916 / 0.5346 / 0.5847 / 0.3963. Transonic rise present, powered below coasting.
Large friction share (0.28 at Ma 0.3) is because this long thin vehicle has wetted area
~20x S_ref; CD0 around 0.5 at Ma 0.3 is on the high side for a clean rocket but not wrong for
a slender body with square fins and rail buttons. No oracle numbers exist to check against.

## Cross-check status

All six oracle files have empty arrays: six tests skip with
`<file>: oracle numbers not supplied yet (oracle='matlab-openrocket-block', empty arrays)`.
No expected values were generated from our code. The comparison logic is tested on in-memory
oracles (clearly not goldens). `test_every_oracle_file_currently_waits_for_its_numbers` should
be deleted when the first oracle lands.
