## Кратко (RU)

- Вердикт: RP-028 / RP-030 / RP-031 приняты, блокеров и major-дефектов нет.
- Независимая сборка CD0 по формулам (4+ геометрий, Ma 0.1-3, coasting и burning) совпала с кодом до 4e-16 по каждому члену:
  пересчёт опорной площади носа ровно один раз, смоченные площади, донное сопротивление с выходом сопла и boattail,
  кольцевые ступени, N оперений, паразитное (3.95/3.96) верны.
- CD0 = 0.5256 при Ma 0.3 для V1D проверен вручную: C_fric 0.283 (Re 1e7 выше R_crit, шероховатость 20 мкм, смоченная
  площадь/S_ref = 83), база 0.132, оперение 0.084, кнопки 0.027. Это не дефект.
- Найденные ограничения (minor): скачки кривой CD (Re_crit при Ma 0.19 +7% по трению; Ma=1 у конического/оживального носа до -11%
  суммарно), табличный билдер не пробрасывает флаг supersonic_shoulder_warning, NaN/пустая сетка Маха принимаются,
  `known_deltas rtol=1.0` для base_step ослабляет проверку total несимметрично.
- Реальный пробел в тестах: существующие тесты пропускали ошибку 2% в трении, базе и оперении, а также грубую сетку Маха
  (шаг 0.05). Добавлены 2 файла тестов; все 13 мутантов сборки и 6 мутантов таблиц/статмаржи теперь убиты.
- Полный прогон, test_model_docs, test_layering, ruff - зелёные.

# QA report RP-028 / RP-030 / RP-031 (commit 70f4496)

Status: PASSED, no blocker, no major. Defects below are minor / informational.

## 1. Independent drag assembly

A second implementation written from `openrocket-aero-proposal.md` section 2 (not from the code), compared per
term and for the total, coasting and burning, Ma 0.1-3 (0.95, 0.99, 1.0, 1.01, 1.05, 1.2, 1.3 included).
Only `nose_pressure_cd` (Stoney tables, RP-022) is reused; the check is how the assembly rescales and sums it.

| Geometry | Features | Worst relative difference |
|---|---|---|
| A | clean, rounded fins, no lug | 3e-16 |
| B | tail boattail gamma=2 (f=0.5), airfoil tapered N=4 fins, hollow lugs l/d=0.5, ogive nose, motor exit area | 2e-16 |
| C | nose 0.06 narrower than reference 0.10, shoulder 0.06->0.10, N=5 fins, lug l/d=3 | 2e-16 |
| D | v2d (annulus step 0.059->0.0572, two boattails gamma>3) | 4e-16 |
| E | v1d with rail buttons | 4e-16 |

No defect. Reference-area rescale of the nose term is applied once (nose area / S_ref: factor 0.36 on C); transitions
use the area difference once; base uses the aft-most diameter and subtracts the exit area only when burning; the
annulus step is counted once; fin drag uses N*t*s from the config; lug area (3.96) is right on all three
`max{}` branches. Haack wetted area is a cone approximation (documented in `config/geometry.py`; about 0.3 % of
friction on V1D).

Convention note: at exactly Ma = 1.0 the code takes the subsonic branch (`<= 1`) in stagnation, friction and fins;
the thesis writes `< 1` / `> 1`. Only the single point Ma = 1.0 (on the default grid) is affected.

## 2. Plausibility, CD0 = 0.5256 at Ma 0.3 (v1d-like with rail buttons)

Hand calculation, rho 1.1, a 340, mu 1.8e-5, L = 1.6221 m, d = 0.08 m, S_ref = 5.0265e-3 m2:

- Re = 1.01e7; R_s/L = 1.233e-5; R_crit = 51*(R_s/L)^-1.039 = 6.43e6 < Re, so roughness-limited:
  C_f = 0.032*(1.233e-5)^0.2*(1 - 0.1*0.09) = 3.305e-3 (smooth value would be 2.86e-3).
- Wetted: body 0.3703 m2, fins 0.048 m2; with form factors the bracket / S_ref = 85.5. C_fric = 0.2826 (code 0.2828).
- C_base = 0.12 + 0.13*0.09 = 0.1317 (full disk, coasting); C_fin,press = 0.0840; C_par = 0.0272; nose 0.
- Sum 0.5256 = code, term for term.

Verdict: correct, not a defect. "High side" only against fat rockets: this is a 20:1 body (wetted area / S_ref = 83),
20 um paint fully rough at Re 1e7, and a full-disk base. (CD at Ma 2.0 is 0.52557, equal to Ma 0.3 within 1e-4;
checked per term, a coincidence, not a clamp.)

## 3. Table builders

- Default grid: 0.05..1.29 step 0.01, 1.30..3.00 step 0.05, 160 points, strictly ascending, contains 0.9, 1.0, 1.3.
- No NaN/non-positive CD on the default grid for 5 vehicles (haack, ogive, conical nose; shoulder; boattail; step),
  coasting and burning; table equals `drag_buildup` at grid points exactly.
- Interpolation error against a 0.0005 Mach grid, away from the curve's own steps: 5e-4..7e-4 (at Ma 0.055). Inside the cell
  that contains a step it is up to 4 % (Re_crit) and 9-10 % (Ma 1 on conical/ogive): a linear table cannot follow a step.
- Burning vs coasting: two explicit tables; burning ignored by the builder would be caught (mutant killed).
- Mach 0 gives CD = 1.01 (Re = 0 hits the Re < 1e4 floor 1.48e-2); the default grid correctly starts at 0.05.

Observed behaviour of the curve (inherited from RP-021/RP-022, informational, D-1/D-2 below):
- Friction jumps +7 % when Re crosses R_crit (V1D flow: Ma 0.19) because (3.79) is not the crossing of (3.78) and (3.80).
- Conical and ogive nose pressure drops 0.175 -> 0.119 (-32 %, nose-area referenced) between Ma 1-eps and 1+eps; total CD
  drops 8-11 % there on a conical/ogive nose with shoulder (0.785 -> 0.697), then rises to a hump at Ma ~1.1. Haack/power/parabolic
  noses do not step. This follows RP-022's documented `Ma = 0.8` reading of (3.87).

## 4. Static margin (RP-030)

Hand calculation: m_s 10 kg at 1.0 m, 2 kg propellant at 1.4 m, burn 4 s, x_cp 1.3 m, d 0.08 m: x_m(0, 2, 4, 10 s) =
1.0667, 1.0364, 1.0, 1.0; SM = 2.917, 3.295, 3.75, 3.75 calibers. Code identical. Sign positive when CP behind CM; a
forward propellant station makes the margin fall on burn (4.79 -> 3.75); a forward inert CG gives 7.08 -> 8.75.
Scalar, (1,) and (n,) x_cp work; mismatched (2,) vs (4,) raises numpy `ValueError`. Diagnostics for v1d-like at Ma 0.1:
x_cp 0.999 m, CNa 8.66 against a hand classical Barrowman 0.996 m / 8.65 (nose CP and body differences expected).
Mutants (sign flip, missing caliber division) both killed.

## 5. RP-031 fixtures

- Six geometries match section 12.3 (lengths, diameters, transitions, fins, lugs). v1d tube 1.3221; v2d step 0.059->0.0572;
  v3d caliber 0.103; lift vehicles have placeholder stations, stated in the file.
- No expected numbers: all oracle arrays empty, flow values null; six skips with a clear message naming file and `oracle`.
  No generated golden. The comparison logic is exercised only on in-memory oracles marked as such.
- `known_deltas` is data; swapping `oracle` to `openrocket-ork` needs no code edit (tested).
- Weakness (D-4): `base_step` rtol 1.0 gives the total comparison a slack of `|base_step|` on top of the true difference
  (which is `base_step` itself), so a total-only oracle that is up to 2*base_step (about 1-3 % of CD on v2d) higher than ours
  passes; the opposite sign fails. Term-level checks still apply when terms are supplied.
- Flow keys use the `FlowReference.explicit` kwargs (`density`, ...) instead of spec §12.5's `density_kg_m3`; spec is
  self-inconsistent there (`explicit(**file["flow"])`), code choice is the working one.
- Spec deviations, all recorded by the developer: `motor_exit_area` argument; `DragBreakdown.supersonic_shoulder_warning`
  bool instead of `warnings` tuple; caliber-invariance test is a plain unit test, not under `tests/properties/`.

## 6. Mutation check and new tests

Mutants applied in memory through a pytest plugin (no source touched). Existing tests (buildup, tables, crosscheck) on:

| Mutant | Killed before | Killed after the new tests |
|---|---|---|
| friction x1.02 | NO | yes |
| base x1.02 | NO | yes |
| fin pressure x1.02 | NO | yes |
| transition x1.02 | (not run) | yes |
| nose x1.02 | yes (1) | yes |
| nose not rescaled / rescaled twice | yes | yes |
| burning ignored / exit area doubled | yes | yes |
| base_step dropped, parasitic dropped, only tail transition, fin on wrong area | yes | yes |
| table builder ignores `burning`, linearized at wrong Mach, ascending check removed | yes | yes |
| static margin sign flip / no caliber | yes | yes |
| default grid coarsened to step 0.05 | NO | yes |

Added (QA write scope, `tests/` only):
- `tests/unit/models/aerodynamics/test_openrocket_buildup_reference.py`: 8 parametrised tests (4 geometries x coasting/burning)
  against the independent assembly at `CROSSCHECK_OPENROCKET` rtol, plus a guard that every term is non-zero in some case.
- `tests/unit/models/aerodynamics/test_openrocket_tables_resolution.py`: grid span/steps/landmarks; interpolation error
  bound away from steps on a haack vehicle and a conical-nose-with-shoulder vehicle.
- `tests/tolerances.py`: `OPENROCKET_TABLE_INTERPOLATION` (rtol 3e-3, measured 7e-4).

## Defects (all minor / informational)

| ID | Severity | Where | Description |
|---|---|---|---|
| D-1 | minor | friction.py (RP-021) via buildup | CD steps +7 % in friction where Re crosses R_crit (Ma 0.19 here); tables cannot resolve it. Method property; document in aerodynamics.tex. |
| D-2 | minor | nose_wave.py (RP-022) via buildup | Conical/ogive nose pressure steps -32 % at Ma = 1 (total CD -8..-11 % with a conical/ogive nose). Decision to confirm with the user; not an RP-028 defect. |
| D-3 | minor | tables.py | `supersonic_shoulder_warning` is dropped: a shoulder vehicle's table above Mach 1 is built with no warning (spec §7.4: silent extrapolation not acceptable). Repro: `build_tabulated_aero_config(geometry_with_shoulder, flow, mach=DEFAULT_MACH_GRID)`, no `warnings.warn`, flag unreachable. |
| D-4 | minor | test_openrocket_crosscheck.py | `known_deltas` rtol 1.0 makes the total check one-sided (see section 5). Use an exact `total - base_step` comparison. |
| D-5 | minor | tables.py | NaN in `mach` passes `_require_strictly_ascending` (NaN row in the table); empty grid accepted; negative Mach gives NaN with RuntimeWarning. Repro: `mach=np.array([0.1, np.nan, 0.3])`. |
| D-6 | minor | stability.py | `reference_diameter=nan` returns NaN, `inf` returns 0, no error (only `<= 0` rejected). Mismatched array shapes raise numpy `ValueError`, not `ConfigError`. |

## Runs

- Targeted: buildup, tables, tables_resolution, crosscheck, stability, buildup_reference: all pass (crosscheck 6 skips by design).
- Full `pytest` (default markers): passed, exit 0 (one run). `tests/test_model_docs.py`, `tests/test_layering.py`,
  `tests/unit/models/aerodynamics`, `tests/unit/metrics`: 370 passed, 6 skipped. `ruff check .` and `ruff format --check .`: clean.
