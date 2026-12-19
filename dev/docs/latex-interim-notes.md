# LaTeX report, interim restructuring pass (2026-12-19)

## Кратко (RU)

- Отчёт `dev/docs/latex/` разложен по схеме пользователя: динамика, модели, анализ, список задач.
- Силы и моменты определены векторами в динамике; модели дают только числа; выводы вынесены в анализ.
- Кориолисов раздел удалён, вместо него системы отсчёта. Добавлены рельеф и переход 3D -> 2D.
- `backlog/backlog.tex` теперь единый список всего, чего не хватает в отчёте и в коде.
- Код не менялся. PDF не собирался (LaTeX не установлен), проверки только текстовые.
- Ниже: что куда переехало, решения, найденные ошибки (отчёт, код, черновик), вопросы.

## Old section -> new home

| Old | New |
|---|---|
| `systems/noninertial.tex` | deleted; `systems/frames.tex` |
| `systems/flight.tex`, force assembly; weight, thrust and aero force definitions, angles, dynamic pressure, reference area in `models/*` | `systems/forces.tex` |
| `models/thrust.tex`, multiple motors | `systems/forces.tex`, Thrust |
| Static margin (`models/aerodynamics.tex`, `analysis/metrics.tex`), stability (`analysis/analysis.tex`) | `analysis/stability.tex` |
| `analysis/analysis.tex`, the rest | same file: thrust curve, misalignment and dispersion, roll and wind, studies |
| 3D to 2D to-do | `analysis/projection.tex` (new) |
| Terrain to-do | `systems/terrain.tex` (new); roughness in `models/atmosphere.tex`, Wind |
| `sec:backlog:static-stability`, `sec:backlog:misalignment-analysis` | removed, now derived in the analysis |
| Transforms owed by `appendix/conventions.tex` | written there: `R(q)`, rail direction, units |
| `appendix/model-inventory.tex` to-do | status table |

All `eq:*` labels cited from `src/` kept. `eq:noninertial:result` removed (nothing cited it), new
`eq:flight:m1-vector` (marked not coded).

## Judgment calls

1. `M_aero` keeps its place in the moment equation, but means only what the force at the fixed `r_p`
   does not cover. This removes the old double count without changing the user's equation.
2. `r_p` stays the centre of pressure (user's name), its station is `x_cp`. The propellant station
   `x_p` was renamed `x_prop` because `r_p` meant both.
3. "Systems" is now titled "Dynamics". Folder and label names stay.
4. Model names in headings are Point mass, 3DOF, 6DOF, as in the user's draft.
5. Long source discussions were shortened. The facts and sources that carry an equation or a number
   were kept. Dropped: forecast error figures, details of weather-model interpolation.
6. Additions not in the old text: momentum derivation of Newton's law, pitch damping including the
   lift part, trim angle from a tilted thrust, steady roll, wind angle at rail exit, density error
   of the constant atmosphere, Barrowman nose and fin equations (as coded).

## Errors found

In the report (fixed):

- Pitch plane: the flow angle was `atan2(v_z, v_x)`, wrong sign since the switch to z down.
- Ellipsoid normal was presented as the partner of `J2` gravitation. It is the plumb line and already
  contains the rotation, so that pairing counts it twice.
- `J2` effect was stated with the wrong sign (weaker at the equator). At a fixed distance it is
  stronger at the equator, weaker at the poles.
- "0.033 m/s2 is an order larger than the J2 correction": they are about equal.
- "A few parts in 10^6" for what remains beyond `J2`: local anomalies are larger. Now "less than about
  10^-4", source still needed.
- "No point on Earth has 9.80665": the value occurs near 45 degrees.
- `x`, `y` were called downrange and crossrange. In the code they are North and East.
- The wind power law used height above sea level. It needs height above ground.
- Stale status: aerodynamics "nothing coded", Barrowman, speed of sound, humidity, pressure relations,
  "pitch-plane model coded", "no event located" (rail release is), centre of mass without a marker.

In the code (not changed):

- `PressureCorrectedThrust` adds `A_e (p0 - pa)` also after burnout: thrust without a burning motor.
  No run uses it yet. Fix before wiring it in.
- The Mach table can be selected, but the constant atmosphere has no speed of sound, so drag is NaN.
- Thrust after the last curve sample keeps that sample's value (`np.interp`). Harmless only if the
  curve ends at zero.
- The apogee metric is above sea level, not above the pad. No impact metric exists.
- Docstrings in `models/` cite LaTeX line numbers. They were already fragile and are now all wrong.

In the user's draft `latex-v2` (not edited), `atm_dynamics.tex` unless noted:

- `sum F = d/dt(m x')` gives an extra `m' x'` term for a rocket. Use `m x'' = sum F`.
- `sum M = d/dt(I omega')` should be `d/dt(I omega)`.
- Rail friction uses the sign of the acceleration. It must be the sign of the velocity.
- Rail reaction has components along `x_r` and `y_r`; it should be `y_r` and `z_r`.
- Simplified parachute: the text says the parachute's aerodynamics are dropped, the equation drops the
  rocket's.
- `theta` is the velocity angle in the point mass and the body angle in 3DOF. These differ by the
  angle of attack.
- Wind is said to be neglected by the point mass. In vector form it is included, only lift is not.
- 6DOF with a reaction wheel also needs the term `omega x h_wheel`.
- `atm_models.tex`: radial gravity `mu / (R_E + r)^2` mixes `r` from the centre with height. Use
  `mu / r^2` or `mu / (R_E + h)^2`.

## Checks

- `tests/test_model_docs.py`: green.
- Text check of `main.tex` and all inputs: inputs exist, environments and braces balanced, all
  references resolve, no duplicate labels or nomenclature entries, table columns match.
- Numerical scratch check: pitch and yaw moment signs (both restoring), 2D/3D split, drag coefficient,
  scalar point-mass form, 3DOF angle, gimbal sign, `R(q)` against `attitude.py`, `J2` vector against
  the gradient, 9.780 and 9.832 m/s2, plumb line at the pad, moving-rail equation, pitch damping.

## Questions for the user

1. Terrain: is it the ground under the rocket (main text) or the roughness in the wind profile (short
   text), or both?
2. Should the rotating-Earth equations stay in the main text while rotation is postponed, or move to
   the appendix?
3. Is it right that the propellant station is now `x_prop` and `r_p` only means centre of pressure?
4. Which real rocket should be used for worked examples?

## Pass 2 (2026-12-19): QA minors and ticket RP-032 (aerodynamics build-up)

QA minors M-1 to M-17 of `qa-report-latex-update.md` fixed, with these notes:

- M-14 (Coriolis size): the term stays out, as the user asked. Instead one sentence in
  `systems/frames.tex`, Flat Earth: rotation moved apogee by about 1.8 m and landing by about 10 m in
  one sounding-rocket case (`architecture-eci-frames.md` section 11, prototype numbers).
- M-7: the yaw moment coefficient is now `C_yaw` (was `C_n`). The normal-force coefficient keeps `C_N`.
- M-4: upward speed is `v_up` everywhere (was `v_h` in `flight.tex`).
- M-15: `model:aerodynamics:reference` / `:angles` are now `sec:systems-flight:reference` / `:angles`.
- M-16: `M_aero` equation stays in `models/aerodynamics.tex` (it is a model output), and
  `forces.tex` now says so. `\delta F_n` in `thrust.tex` stays for the same reason.
- M-10: nomenclature entries added for `rho_0, p_0, T_0, mu_ref, T_ref, S, h_b, p_b, eta`, `s` (rail),
  `k_x, k_y` (ground slope, renamed from `a, b`), `L_body`, `p, r` (body rates). Not changed: `a` speed
  of sound is now free of the ground slope; `w` (mixing ratio and velocity) is cross-referenced.
- M-11, M-12, M-13: status table, backlog lists. Added: static margin metric (in progress), measured
  profile (no run, no branch), three code defects, console rule.
- M-8: `l` in the Reynolds number is now `L_body` (body length without fins).

RP-032 (LaTeX part). Order used: the `.tex` labels land first, marked `\notsim{coded on the stage 4
branch}`, because the citing code is on `wt/stage4-aero`. The `\notsim` markers and the status text
must be corrected when that branch merges. Spans are positional: every `\notsim` stands after its own
label and before the next label.

Other new text: `models/aerodynamics.tex`, subsubsection "Component build-up" with a limits list
(Mach ranges, lift only to Mach 1, zero-angle drag, friction switch at Mach 1, one-altitude Reynolds
number, reference areas). `x_cp` now depends on Mach number under that source (through `beta`).
The `gamma` of the thesis for the boattail is renamed `f_bt`. `Re` is declared in `aerodynamics.tex`
(not in `atmosphere.tex` as the architecture doc says).

### Labels to connect after merge

Each needs an `Implements:` line in the code of the stage 4 branch, and its `\notsim{coded on the
stage 4 branch}` removed at that point. Suggested owner module in brackets.

| Label | Where | Equation | Thesis | Owner |
|---|---|---|---|---|
| `eq:aero:reference-area` | `models/aerodynamics.tex` | `d_ref`, `S_ref` | 3.1.3 | `config/geometry.py` |
| `eq:aero:area-conversion` | same | `C = (A_part/S_ref) C^bullet` | 3.75 | `openrocket/buildup.py` |
| `eq:aero:cx0-buildup` | same | sum of seven terms | 3.97 | `buildup.py` |
| `eq:aero:skin-friction` | same | `R_crit`, `C_f` regimes | 3.78-3.81 | `friction.py` |
| `eq:aero:skin-friction-mach` | same | `C_fc` | 3.82-3.84 | `friction.py` |
| `eq:aero:skin-friction-area` | same | `C_fric` | 3.85 | `friction.py` |
| `eq:aero:stagnation-cd` | same | `q_stag/q`, `C_stag` | B.1, B.2 | `stagnation.py` |
| `eq:aero:nose-joint` | same | `0.8 sin^2` | 3.86 | `nose_wave.py` |
| `eq:aero:nose-pressure` | same | conical, three Mach regimes | 3.87, B.3-B.6 | `nose_wave.py` |
| `eq:aero:nose-ogive` | same | ogive factor | B.8 | `nose_wave.py` |
| `eq:aero:nose-stoney` | same | `C_0 (C_3/C_0)^log4(f_N+1)` | B.9 | `nose_wave.py` |
| `eq:aero:transition-shoulder` | same | shoulder as nose | 3.4.3 text | `transitions.py` |
| `eq:aero:transition-boattail` | same | `xi(f_bt)` and ring area | 3.88 | `transitions.py` |
| `eq:aero:base-drag` | same | `C_base` | 3.94 | `base.py` |
| `eq:aero:base-step` | same | `C_step` | OpenRocket source | `base.py` |
| `eq:aero:fin-leading` | same | `C_LE_perp` | 3.89, 3.90 | `fins_drag.py` |
| `eq:aero:fin-pressure` | same | `C_fin` | 3.91-3.93 | `fins_drag.py` |
| `eq:aero:parasitic` | same | lugs | 3.95, 3.96 | `parasitic.py` |
| `eq:aero:cna-component` | same | `2[A(l)-A(0)]/S_ref` | 3.19 | `normal_force.py` |
| `eq:aero:cp-component` | same | `x_i + (l A - V)/(A - A0)` | 3.28 | `normal_force.py` |
| `eq:aero:cna-sum` | same | slope sum and weighted station | 3.29 | `normal_force.py` |
| `eq:aero:fin-cna` | same | fin slope with `beta`, `k_ff`, `K_T` | 3.40, 3.53, 3.54, 3.56 | `normal_force.py` |
| `eq:aero:fin-cp` | same | fin centre of pressure | 3.34 | `normal_force.py` |
| `eq:aero:static-margin` | `analysis/stability.tex` | `SM` | -- | `metrics/stability.py` |
| `eq:mass:cm` | `models/mass.tex` | `x_m(t)` | -- | `models/mass/centre_of_mass.py` |
| `eq:atmosphere:viscosity` | `models/atmosphere.tex` | Sutherland | -- | `models/atmosphere/viscosity.py` |

Differences from `architecture-openrocket-aero.md` section 11.1: friction is split in three labels
(the original `eq:aero:skin-friction` still exists and means the first part), nose pressure in four,
fin pressure in two, and `eq:aero:reference-area`, `eq:aero:area-conversion`, `eq:aero:base-step` are
new. A docstring that cites only the original label set still resolves.

Doubts to settle on merge: (1) the quadratic bridge and the fit at Mach 0.8 in `nose_wave.py` are
choices of the code, not of the thesis (text says so, `\restodo` added); (2) `C_3` tables were copied
from OpenRocket and not compared with Stoney (`\restodo`); (3) the code uses `n_f/2` for any fin
count; (4) the fin-CP offset uses the leading-edge sweep length (equals Barrowman's formula).
