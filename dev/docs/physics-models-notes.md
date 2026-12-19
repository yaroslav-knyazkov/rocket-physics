# physics-models notes

Branch work: code for models the LaTeX report already describes. Equations re-derived by hand
from `latex-update` tree (read-only). English; running log.

## Equation checks (all re-derived)

- Reduced mass (mass.tex): `m_s (x_s-x_m)^2 + m_p (x_p-x_m)^2 = mu (x_p-x_s)^2`, `mu = m_s m_p/(m_s+m_p)`. Correct.
- Tensor form `mu (|d|^2 1 - d d^T)`: correct (same algebra, parallel-axis tensor).
- Grain inertia (thrust.tex): hollow cylinder `Ixx = m(ro^2+ri^2)/2`, `Iyy = m[(ro^2+ri^2)/4 + l^2/12]`: correct. Core burner `ri^2 = ro^2 - m/(pi rho l)`: correct.
- Pressure correction `T = T_meas + Ae (pa0 - pa)`: correct, burning only.
- Isp-based flow: correct.
- Gravity `g0 (R/(R+h))^2`, 0.3 % at 10 km (exact 0.313 %), flat-Earth error x/R = 0.054 deg at 6 km: correct.
- Impact interpolation `t_k + h_k/(h_k - h_{k+1}) (t_{k+1}-t_k)`: correct.
- ISA exponent `-g0/(L R)`, isothermal `exp(-g0 dH/(R T))`: correct; 16 m at 10 km geopotential vs geometric: 15.7 m, correct.
- Doubt (not an equation): atmosphere.tex says ISO 2533:1975 equals USSA-1976 "below 50 km". constants.tex says "identical up to 50 km"
  citing the USSA Foreword. Not re-verified here (no access to the standards); the layer values used are USSA-1976.

## 1. ISA

- `models/atmosphere/isa.py`: `Isa`/`IsaConfig` (renamed from `IsaTroposphere`; registry name `atmosphere.isa` unchanged).
- Layers 0-6 from USSA-1976 Table 4 (base H, lapse); T_b, p_b built by recursion from sea level, they reproduce published base pressures within 7e-6.
- Height: geopotential by default (bit-identical below 11 km, report neglects 16 m). `altitude_kind="geometric"` converts with r0 = 6356766 m.
  Geometric 20/30/50/80 km match the published USSA-1976 table (T within 0.005 K, p within 2e-4, rho within 5e-4).
- Above 84.852 km: isothermal at 186.946 K (finite, smooth); no ModelError any more.
- Wyoming fallback: standard-day sounding is continuous at the hand-over (1e-6). Real sample day: density jumps -1.3 % at 16078 m (T 210.45 K vs ISA 216.65 K), documented not blended.
- Decision for orchestrator: default geopotential-as-given (chosen to keep results bit-identical) means a run that passes true geometric h has 2 % density error at 30 km unless it sets `altitude_kind="geometric"`.
- Missing LaTeX labels: ISA equation block has no `\label{eq:...}`, so no `Implements:`.

## 2. Gravity

- `models/gravity/inverse_square.py`, registry `gravity_magnitude.inverse-square`. `g0 (R_E/(R_E+h))^2`, scaled to g0 (apparent gravity).
- mu_E/R_E^2 = 9.7983 vs g0 = 9.80665: 0.085 %, centrifugal part plus the 45 deg latitude convention; stated in module docstring.
- Constant added: `EARTH_EQUATORIAL_RADIUS_M` (constants.tex R_E).
- Missing LaTeX label: inverse-square equation has no label.

## 3. Inertia

- `models/mass/inertia.py`: `reduced_mass`, `pitch_inertia` (Implements eq:mass:inertia-yy), `inertia_tensor` (eq:mass:inertia-tensor), `diagonal_tensor`.
  Stations are inputs (aft of nose tip, may be arrays); no import of the centre-of-mass module (not on this branch).
- `models/thrust/grain.py`: `hollow_cylinder_inertia`, `core_burner_inner_radius`, `end_burner_length`. Whole-surface burner not coded (no equation in the report).
- Checks: direct parallel-axis sum about x_m, two-point-mass tensor from the definition, solid/shell/solid-minus-core cylinders, empty and full limits.
- Not wired into a run (docstrings say so). Missing labels: grain inertia equation, core-burner radius.

## 4. Metrics and bug

- `metrics/impact.py`: `apogee_above_ground`, `impact` -> `Impact(time, x, y, ground_range, speed)`, NaN when the member does not land; `landed` property.
  Pad = first sample altitude (default) or explicit `ground_height`. Search starts at apogee, so pad samples never count.
- Existing `apogee`/`apogee_time`/`rail_exit_speed` unchanged. Not added to `SimulationResult.metrics` (scalar dict cannot hold per-member NaN arrays): decision left to the orchestrator.
- `PressureCorrectedThrust`: new required config field `burn_time_s`; correction only for `0 <= t < burn_time_s`.

## Missing LaTeX labels (for later)

ISA equation block, inverse-square gravity, grain inertia (`thrust.tex`), core-burner radius, centre of mass `x_m`, impact interpolation, pressure-corrected thrust equation.
