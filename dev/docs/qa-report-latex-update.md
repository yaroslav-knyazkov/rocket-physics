## Кратко (RU)

- Независимая проверка отчёта `dev/docs/latex/` после промежуточной реструктуризации (коммит 309a972).
- Блокеров и major-дефектов нет. Все уравнения пересчитаны вручную и числами: знаки моментов (C_m, C_n), разложение 3D->2D и C_D, преобразования ECI/NED, подвижный рельс, J2 (против градиента потенциала), скалярная форма V/theta из векторной, колебание по тангажу (против численного интегрирования 3DOF), trim, угол ветра на сходе с рельса, инерция, атмосфера. Ошибок в физике не найдено.
- Утверждения "coded / not coded" и таблица статусов сверены с `src/` и с ветками (`wt/altitude-density`, `wt/stage4-aero`): совпадают; найдены мелкие пропуски (статический запас RP-030 и выбор измеренного профиля не отмечены как "в работе").
- LaTeX без компилятора: скобки, окружения, ссылки, таблицы, метки в порядке (дубли меток только в комментариях); `tests/test_model_docs.py` зелёный (20 passed).
- Потери содержания: только то, что снято по просьбе пользователя (noninertial) плюс несколько мелких формул; единственное осмысленное: оценка силы Кориолиса (0,044 м/с2) исчезла.
- 17 minor-замечаний: конфликты обозначений (phi_0 геодезическая против phi геоцентрической, V_h/v_h, C_N/C_n, l в Re), рамка "ракета" с началом в ЦМ против станций от носа, смешение систем координат в сумме моментов, пара пробелов в списке задач.

# QA report: LaTeX interim restructuring (wt/latex-update)

Scope: `dev/docs/latex/` at HEAD 309a972 (compared with HEAD~1). Method: own derivation first, then author's notes
(`dev/docs/latex-interim-notes.md`). No `.tex` file was changed. Numerical scripts were run in the scratchpad only.

## Verdict

PASS with 17 minor findings. 0 blocker, 0 major.

## 1. Physics and consistency

Each row: what was checked, how, result.

| Area | Check | Result |
|---|---|---|
| Axes | x forward, y starboard, z down: x cross y = z (conventions.tex:7-13) | OK |
| Aero force sign | F = -qS(C_X,C_Y,C_Z): C_X is drag-like, C_Z>0 for alpha_z>0 gives force along -z (up), restoring | OK |
| Moment arm | (r_p - r_m) x F, hand cross product: (0, L A_z, -L A_y) = qS L (0, -C_Z, +C_Y) (forces.tex:133-138) | OK |
| C_m, C_n | C_m = -SM C_Z (nose-down for nose-up alpha), C_n = +SM C_Y (nose to starboard for nose to port); both restoring for SM>0 (stability.tex:24-39) | OK |
| Thrust tilt | e_T = cos d e_rx - sin d e_rz; M = -T (x_t - x_m) sin d about e_ry, nose-down for d>0 (forces.tex:51-53,147) | OK |
| 3DOF components | written out equations (flight.tex:146-157): axis (cos,sin), upper side (-sin,cos); signs of C_Z terms | OK |
| 3DOF oscillation | Integrated the planar equations of flight.tex:146-166 numerically (alpha=0.05 rad start) against stability.tex:74-101: half-period 0.11704 s vs predicted 0.11709 s, peak ratio 0.9466 vs 0.9468 | OK |
| Z, K, omega_n units | omega_n^2 [1/s^2], Z, K [1/s] dimensionally checked | OK |
| Trim | alpha_trim = -T (x_t - x_m) d / (qS d_ref C_Za SM): sign negative (nose below flow) for d>0; off-axis CM: T z_m, equivalent d = -z_m/(x_t - x_m) (analysis.tex:39,49) | OK |
| 3D->2D | tan alpha_z = tan alpha_t cos phi, tan alpha_y = tan alpha_t sin phi; C_Z = C_N cos phi, C_Y = C_N sin phi; C_m = C_m2D cos phi, C_n = -C_m2D sin phi (projection.tex:62-108); symmetry order alpha^(n_f-1) of first anisotropic term re-derived with complex-variable argument | OK |
| C_D | C_D = C_X cos a + C_N sin a derived from -F . v_rel_hat (projection.tex:133); 9 * (5 deg)^2 = 0.069 | OK |
| V, theta form | e_V, e_theta, e_psi triad; d(v)/dt projection; gravity components -g sin, -g cos, 0 (flight.tex:58-89) | OK, no wind. The text states the restriction. With wind the generic projections of projection.tex:34-40 give the extra terms (T-D)(v_rel_hat . e_theta) etc.; not written out, see M-5 |
| ECI/NED | r0 vector against ECEF->NED projection at 40 deg, h0=100 m (frames.tex:54-59): matches to 1e-9 | OK |
| Rotation | s_site, v_site derivative; v_air; 465 m/s (frames.tex:65-83) | OK |
| Moving rail | r = R(r0 + s e), v, and a = e_rx s'' + 2 Om x e_rx s' + Om x (Om x r): finite differences of r(t) agree to 6e-6 (a ~ 3 m/s^2); projection removes the Coriolis part (frames.tex:127-143) | OK |
| g vs g0 | 9.814 - 0.034 = 9.780; g0 is apparent gravity (frames.tex:103-119) | OK |
| J2 | vector form (gravity.tex:63-67) against numerical gradient of the potential at 0/30/45/90 deg: max diff 7e-6 m/s^2. Equator 9.8142, pole 9.8321, equator minus Om^2 R_E = 9.7803, 0.53 % (backlog.tex:223-227) | OK |
| Ellipsoid | tan phi = (1-e^2) tan phi_gd; tan(phi_gd - phi) formula, max 0.192 deg, 0.033 m/s^2, 21 km break-even (backlog.tex:229-242) | OK |
| Atmosphere | ISA exponent, isothermal layer, virtual temperature factor 0.608, epsilon 0.622, Sutherland, geopotential 16 m at 10 km, 1 % per 100 m (9.6e-5 1/m), 9/26/66 % at 1/3/10 km (backlog.tex:251-261) | OK |
| Mass/inertia | parallel axis sum collapses to mu (x_prop - x_s)^2; tensor form; core-burner r_i, end-burner length, hollow-cylinder inertias; 5 % own-inertia example; roll factor 2 | OK |
| Static margin drift | x_m(0)-x_m(t_b) = (m_prop0/m_0)(x_prop - x_s); sign of Delta SM | OK |
| Thrust | T = mdot v_e + A_e (p_e - p_a); T(t,p_a); Isp relation; 100 N vacuum gain for 10 cm^2 | OK |
| Momentum derivation | forces.tex:168-171 reduces to m dv - mdot v_e e dt | OK |
| Parachute | V_descent = sqrt(2mg/(rho S C_D)); riser sign, closing rate, taut/slack branches | OK |
| Terrain | chain rule for dh_AGL/dt; interpolation formula | OK |
| Barrowman | cone nose slope 2, x_cp 2/3 L_n; fin formula identical to code `barrowman.py` and to Barrowman/Niskanen | OK |
| Wind at rail exit | alpha = arctan(W/V), 5/25 m/s -> 11.3 deg (analysis.tex:102-105) | OK |
| Gravity numbers | 0.31 % at 10 km, 0.054 deg at 6 km, 0.031 %/km, J2 +0.16 %/-0.32 % | OK |

### Minor findings (physics/consistency)

- **M-1 (minor) frames.tex:28 vs appendix/conventions.tex:86-99.** The frame table says the rocket frame has its origin at the centre of mass, but every position vector (r_m, r_t, r_p) is `-x ê_rx` from the nose tip. Fix: say "axes parallel to the body axes; position vectors are measured from the nose tip, moments are taken about the centre of mass".
- **M-2 (minor) forces.tex:118-122.** The moment sum crosses rocket-frame arms (r_t - r_m) with `F_thrust`, `F_aero`, which by conventions.tex:80-82 are NED vectors. Fix: write `F^r_thrust`, `F^r_aero` (as flight.tex:194-195 already does) or state that the sum is in rocket axes.
- **M-3 (minor) frames.tex:36, nomenclature frames.tex:166 vs gravity.tex:58,125.** `phi_0` is the geodetic latitude, while bare `phi` is geocentric and `phi_gd` is geodetic. The p-hat vector and r0 are correct only with the geodetic angle (error up to 0.19 deg). Fix: rename `phi_0` to `phi_{gd,0}`.
- **M-4 (minor) flight.tex:143,180 vs projection.tex:19 and nomenclature (analysis).** `v_h` is the upward speed (3DOF) and `V_h` the horizontal speed (projection). Fix: use `v_up` in the 3DOF text, keep `V_h` for horizontal.
- **M-5 (minor/info) flight.tex:53-89,103-107.** The scalar form is derived without wind and says so. With wind, thrust and drag act along `v_rel_hat`, not `e_V`, and the equations become `m V' = (T-D)(v_rel_hat . e_V) - m g sin(theta)`, `m V theta' = (T-D)(v_rel_hat . e_theta) - m g cos(theta)`, `m V cos(theta) psi' = (T-D)(v_rel_hat . e_psi)`. One more sentence would make the link to projection.tex:34-40 explicit and also makes clear that for V<0 with T>0 the scalar form (thrust along +e_V) and the vector form (thrust along v_rel_hat) differ; the coded model follows the scalar form.
- **M-6 (minor) forces.tex:159-181.** The rotational equation uses `I dω/dt`, i.e. drops `dI/dt ω`. The text mentions jet damping only. Both terms are of order mdot l^2 omega and are usually dropped together. Add one sentence.
- **M-7 (minor) C_N (normal) vs C_n (yaw moment), projection.tex:89-116 and stability.tex:25-27.** They differ only by case. Fix: write the normal-force coefficient `C_{N}` as `C_{\mathrm{nf}}` or the yaw moment as `C_{\mathrm{yaw}}`; at least say it in the nomenclature entries.
- **M-8 (minor) aerodynamics.tex:17.** `Re = rho |v_rel| l / mu` uses `l` which is not defined (reference length: `d_ref` or body length) and is easily mixed with `ℓ`, `C_l`. Fix: define `l`.
- **M-9 (minor) frames.tex:137, rail.tex:12-20.** `ê_rx` is the rocket axis everywhere else; here it stands for the rail direction in NED_0 (`R_Ω ê_rail`). It is equal to the axis only while the rocket is on the rail. Fix: use `ê_rail(t)` or note it.
- **M-10 (minor) nomenclature symbols that mean two things or are missing.** `a` speed of sound vs the ground slope `a x + b y` (terrain.tex:85); `w` mixing ratio vs velocity component (cross-referenced, acceptable); `r` yaw rate (aerodynamics.tex:114) vs `r = ||r||` (gravity.tex:39); `S` Sutherland constant vs `S_ref`; `s` rail travel vs `s` displacement vector. Missing from nomenclature: `l`, `eta`, `rho_0`, `p_0`, `T_0`, `mu_ref`, `T_ref`, `S` (Sutherland), `h_b`, `p_b`, `s`, `r` (yaw rate), `a`, `b`. All are defined in the text next to the equation, so reading is possible.

## 2. Code claims against `src/`

Checked each `\notsim`, `model-inventory.tex` row and `backlog.tex` list item against this tree and against `wt/altitude-density` and `wt/stage4-aero` (`git diff main <branch>`, read only).

Confirmed:
- Point mass, scalar form, with rail: coded and run. 3DOF/6DOF/planar: stubs that raise (`rhs_planar.py`, `rhs_6dof.py`); layouts 7 and 14 exist in `types/state.py` (states.tex ok).
- `R(q)` coded (`dynamics/attitude.py`) and not used by a run. `frames.py` only converts rail angles (frames.tex `\notsim` ok).
- Constant gravity + flat direction only registered. `CompositeGravity` exists.
- Mass: `LinearBurnMass` only wired; `from_curve.py` exists, not wired. Thrust: curve from motor config, `PressureCorrectedThrust` exists and adds the correction after burnout (confirmed in code), not selectable.
- Aero: linearized and tabulated registered; tabulated is Mach-only and returns NaN with the constant atmosphere (no speed of sound). Barrowman nose + fins helper: matches the formulas in aerodynamics.tex:59-73.
- Atmosphere: only `constant` registered on this tree; ISA is troposphere-only with no clamping (statement atmosphere.tex:77 correct); Wyoming profile falls back to ISA above its top and holds first values below (atmosphere.tex:96-97 correct).
- Wind: `ZeroWind` only, not read. Metrics: apogee, apogee time, rail exit speed only; rail exit speed is the refined release speed (metrics.tex:30). Events: `numerics/events.py` used for the rail release by bisection; no other event (integration.tex).
- `config/dispersion.py` exists, no run reads it (analysis.tex:21).
- Branches: `wt/altitude-density` = density at the rocket's altitude and ISA registered (matches "in progress", backlog.tex:17-19). `wt/stage4-aero` = viscosity (RP-019), `centre_of_mass.py` (RP-029), build-up aero (RP-020..027), total drag RP-028, static margin RP-030 (`metrics/stability.py`) (matches viscosity, x_m(t), build-up "in progress").

Findings:
- **M-11 (minor) backlog.tex:47-48, stability.tex:7, model-inventory.tex (no row).** Static margin (`metrics/stability.py`, RP-030) is already on `wt/stage4-aero`. The report lists "Static margin over time" under "equations are here, only the code is missing". Fix: move it to "In progress on other branches" and add a row to the inventory.
- **M-12 (minor) model-inventory.tex:30 and backlog.tex:19.** "measured profile ... run: in progress". `wt/altitude-density` registers the ISA only; the measured (Wyoming) profile is still not selectable on any branch. Fix: split the row, "ISA: in progress; measured profile: no".
- **M-13 (minor) backlog.tex (report-wide).** Items from `dev/docs/latex-interim-notes.md` that are code defects but not in the to-do list: thrust after the last curve sample keeps the last value (`np.interp`); apogee metric is above sea level and there is no impact metric (the second is half covered by terrain.tex:29); docstrings in `src/` cite LaTeX line numbers (for example `aerodynamics.tex:137`, `atmosphere.tex lines 52-58`) and are all stale. Add three lines to "Output" or "Written as code".

## 3. Content that disappeared

Method: every `equation`/`align` block of HEAD~1 `.tex` files was searched in the new tree (whitespace-insensitive), plus section titles and labels. 60 blocks were not found verbatim; all were read. Result:

- Reworded or renamed, same content (x_cm -> x_m, x_p -> x_prop, bar x_i -> x_cp,i, vector form of wind power law, F_weight, thrust equation, Barrowman sum, C_Z formulas, alpha_z = theta - chi, ISA, Sutherland, etc.): not lost.
- Moved: force, moment, angle of attack, dynamic pressure and reference area to `systems/forces.tex`; static margin and omega_n to `analysis/stability.tex`; multi-motor sum to `forces.tex:58`.
- Removed by user request: `systems/noninertial.tex` (Coriolis, centrifugal, `eq:noninertial:result`). Covered by `frames.tex` (rotation vector, apparent gravity, moving rail) except as listed below. No code cites `eq:noninertial:result`.
- Dropped without a replacement (all small):
  - **M-14 (minor) Coriolis size.** "At 300 m/s the Coriolis term is at most 4.4e-2 m/s^2 (about 0.3 % of g0)" and "residual centrifugal term at most Om^2 |s| = 5e-5 m/s^2 at 10 km" (old noninertial.tex). Only the landing/apogee effect (10 m / 2 m) is kept in backlog.tex:87-88. Suggest one sentence in frames.tex:97-98.
  - Closed forms `m(t) = m_0 - m_prop0 t / t_b`, `m_b = m_0 - I_tot/(g0 Isp)`, `dSM/dt = -(1/d_ref) dx_m/dt`, `d_s = -(m_prop/m) d`, `d_p = (m_s/m) d`, the Taylor expansion `C(x) = C(x0) + grad C . (x - x0)`, `p_a(h) = p_0`, `T_a(h) = T_0` of the constant atmosphere. All are trivial consequences of the kept equations; the tensor derivation now says "the same steps" without showing `d_s`, `d_p`.
  - Old subsection "Roll equilibrium and off-axis weathercocking" and "Dispersion parameters" were rewritten (steady roll, wind angle, random-input table); no equation lost.
- Labels removed: `eq:noninertial:result`, `sec:systems-noninertial`, `model:aerodynamics:{dynamic-pressure,force,moment}`, `sec:backlog:{misalignment-analysis,static-stability}`. No reference to any of them remains (every `\ref` resolves; checked by script).

## 4. LaTeX validity (no compiler)

Scripted checks over all `.tex` files:
- Braces balanced, `\begin/\end` balanced, `\left/\right` balanced, no odd `$` counts, table columns match their column spec (37 files, 0 problems).
- Every `\ref`/`\eqref` target exists (80 distinct references). No duplicate `\label` in live code. Four "duplicates" are in comments only (`model:wind`, `sec:analysis`, `sec:systems`, `sec:backlog:space-flight`).
- All control sequences used are in LaTeX core, amsmath, bm, xcolor, or the project macros of `preamble.tex` (`\notsim`, `\simtodo`, `\restodo`, `\ai`, ...). `\ifthenelse` comes from ifthen via nomencl. No missing package found.
- `tests/test_model_docs.py`: 20 passed (Implements labels resolve, eq labels covered or marked `\notsim`/`\simtodo`, model families match).
- Nomenclature: no symbol is declared twice with the same meaning. Symbols with two meanings are listed in M-4, M-7, M-10 and the deliberate ones documented in the entries (`mu`, `q`, `w`, `T`). The `\varphi` conflict is M-3.
- **M-15 (minor) systems/forces.tex:91,96.** `\label{model:aerodynamics:reference}` and `\label{model:aerodynamics:angles}` sit in `systems/forces.tex` and follow an unnumbered `\paragraph`, so `\S\ref` prints the enclosing subsubsection number (the target is "Aerodynamic force"); the `model:` prefix is misleading after the move. No build error. Rename to `sec:systems-flight:reference`, `sec:systems-flight:angles` and update the refs in aerodynamics.tex.

## 5. Structure against the user's request

- Forces only in dynamics: yes for weight, thrust, aero force and the moment sum (`forces.tex`). Remaining definitions in models:
  - **M-16 (minor)** models/aerodynamics.tex:106-116 defines the remaining moment `M_aero` as an equation (damping, roll drive), while forces.tex:124-128 only describes it in words. models/thrust.tex:117-121 adds `δF_n` to `F_thrust` and thrust.tex:103-106 repeats the tilt. Either keep (they are model outputs) and say so, or move the `M_aero` equation to forces.tex.
- Models as equations with short origin and meaning: yes for gravity, mass, thrust, aerodynamics, atmosphere. A few passages are analysis, not model:
  - **M-17 (minor)** gravity.tex:43-44,79-80 (error of constant g and flat direction), atmosphere.tex:58 (constant density "overestimates drag"), thrust.tex:125-132 (literature figures on misalignment noise). Short; either leave with a one-line forward reference to `backlog:gravity-selection`, or move.
- Analysis separate: stability, inertia, analysis, projection, metrics; none of them defines a force.
- To-do list completeness against `dev/docs/backlog.md`: A1-A5, B (all 9 items), C (4), D (7), E (2) and the console-output topic are all present in backlog.tex. Missing details: the console-output placement rule (no printing in the core, wrapper in `presentation`), RP-033 of the stage 4 line (not identified in the report), and items in M-11, M-13. The `\restodo`/`\notsim` markers in the report are all reflected.

## Summary of counts

| Severity | Count | IDs |
|---|---|---|
| blocker | 0 | |
| major | 0 | |
| minor | 17 | M-1 ... M-17 |

Most useful to fix first: M-3 (rename `phi_0`), M-1 and M-2 (frame statements), M-4/M-7/M-8 (symbols), M-11/M-12 (status rows), M-14 (Coriolis magnitude sentence).

## Scratch checks (not committed)

`C:/Users/KNYAZKOVs/AppData/Local/Temp/claude/s/641117862306/scratchpad/{num.py,osc.py,chk.py,lost.py,titles.py,tab.py}`
