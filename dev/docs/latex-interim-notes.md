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
