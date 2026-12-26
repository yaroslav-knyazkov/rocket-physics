# Architecture: drag at angle of attack (D5) + OpenRocket normal force at alpha and supersonic Mach

## Кратко (RU)

- Документ выбирает метод «сопротивление при угле атаки» (решение D5) и уточняет нормальную силу до уровня OpenRocket (сверхзвук K1/K2/K3, трансзвуковой мост, сдвиг ЦД оперения с Махом).
- Решающий факт: наш `loads.py` раскладывает силу на осевую (C_A вдоль оси ракеты) и нормальную (C_N). Полное сопротивление по потоку получается само: C_D = C_A cos α + C_N sin α. MATLAB-метод пользователя (a) — это уже полное C_D по потоку; его члены 2α², C_dc·A_p/S·sin³α и индуктивное CL²/(πAR e) — это проекции нормальной силы. Подать (a) как C_A — двойной учёт (+32 % к сопротивлению при 10°).
- Выбор: метод OpenRocket целиком — (1) осевой множитель C_A = f(α)·C_D0(M) (1 → 1.3 при 17° → 0 при 90°, смена знака хвостом вперёд) и (2) нелинейная нормальная сила OpenRocket: корпус C_Nα·sin α + подъёмная сила корпуса Галейса 1.1·(A_plan/A_ref)·sin²α + оперение с K1+K2α+K3α² и срывом 20°. Вместе они воспроизводят всю физику метода (a), но в правильных осях и до Mach 3.
- Таблица пользователя c_A(M, α) по-прежнему перекрывает умолчание (нужно подключить её в конфиг сценария — сейчас не подключена).
- Нормальная сила: K1, K2, K3 точно по Буземану (без линейной интерполяции OpenRocket), мост 0.9–1.5 — полином 4-й степени OpenRocket вместо нашей прямой 1–1.5, ЦД оперения смещается с 0.25 MAC (M ≤ 0.5) к эмпирике (3.35) (M ≥ 2) полиномом 5-й степени (3.36).
- Попутно исправляется ошибка: сейчас при полёте хвостом вперёд (α > 90°) осевая сила толкает ракету по движению.
- Контракт `LiftingAero` расширяется методом `normal_force(mach, alpha_t)`; `normal_slope(mach)` остаётся (предел α → 0 для 2D/EKF и частоты тангажа).
- Тикеты AD-1…AD-6 и LaTeX (`dev/docs/latex-pending/de-a5.tex`) — в конце документа.

## Contents

1. [Scope and inputs](#1-scope-and-inputs)
2. [The decisive check: axial/normal split in `loads.py`](#2-the-decisive-check-axialnormal-split-in-loadspy)
3. [Candidates and comparison](#3-candidates-and-comparison)
4. [Recommendation](#4-recommendation)
5. [Equations for implementation](#5-equations-for-implementation)
6. [Interfaces, components, files](#6-interfaces-components-files)
7. [Non-functional decisions](#7-non-functional-decisions)
8. [Reference values for tests](#8-reference-values-for-tests)
9. [Tickets](#9-tickets)
10. [LaTeX to add](#10-latex-to-add)
11. [Rejected options](#11-rejected-options)
12. [Risks and open items](#12-risks-and-open-items)

Previous stage docs: `architecture-dof-ekf.md` (loads seam, §3.3/§4.2-4.6), `architecture-openrocket-aero.md` (C_D0 build-up, §8 normal force).

## 1. Scope and inputs

Problem: `BodyDragAxial` (`src/rocket_physics/dynamics/loads.py:121-134`, `TODO(D5)`) returns `C_A = C_D0(Ma)` at every angle; the normal force (`loads.py:377-406`) is linear, `C_N = C_Na(Ma) alpha_t`. The fin slope above Mach 1 uses only Busemann `K1` with a project-made straight-line bridge Mach 1 -> 1.5 (`models/aerodynamics/openrocket/normal_force.py:266-305`), and the fin CP is fixed at 25 % MAC (`normal_force.py:233-249`).

Constraints already decided by the user: D4 (OpenRocket curves to Mach 3; data that does not cover the Mach number -> `ModelError`), D5 (use `c(Ma, alpha)`; default = OpenRocket's alpha correction; a user table overrides). The user delegated the choice of the drag-at-alpha method ("evaluate each and choose the most precise"): this document gives one recommendation.

Sources (all read-only; citations below use these short names):

| Short name | Path | Notes |
|---|---|---|
| `BDC` | `<scratchpad>/or-src/BarrowmanDragCalculator.java` | OpenRocket (current dev branch, untrusted copy) |
| `FSC` | `<scratchpad>/or-src/FinSetCalc.java` | idem |
| `SCC` | `<scratchpad>/or-src/SymmetricComponentCalc.java` | idem |
| `thesis` | `<scratchpad>/or-src/techdoc.pdf` | Niskanen, *Development of an Open Source model rocket simulation software*, 2009. Pages are **printed** page numbers; PDF page = printed + 9 |
| `matlab` | `C:/Users/KNYAZKOVs/Desktop/yaro/rocket-physics/temp/cd_mach_03_same.m` | the user's build-up; `_increase_D.m:109-137`, `_decrease_D.m:105-130` are the same block |

`<scratchpad>` = `C:/Users/KNYAZKOVs/AppData/Local/Temp/claude/s/641117862306/scratchpad`. These files are temporary: section 5 transcribes every formula needed, so the developer does not need them.

**Library docs (Context7):** not needed — no third-party library API is involved (numpy/scipy usage is unchanged from the existing modules).

## 2. The decisive check: axial/normal split in `loads.py`

`total_loads` (`loads.py:277-326`) sums `F_A = -q S C_A(Ma, alpha_t) e_x` (`_axial`, `loads.py:357-374`, body x axis) and `F_N = -q S C_N e_perp` (`_normal`, `loads.py:377-406`, perpendicular to the body axis, in the plane of the cross-flow). The aerodynamic force resolved into wind axes is therefore, exactly,

    C_D(wind) = C_A cos(alpha_t) + C_N sin(alpha_t)
    C_L(wind) = C_N cos(alpha_t) - C_A sin(alpha_t)

So **the drag rise with angle of attack is already produced by the normal force**: `C_N sin(alpha)` = `C_Na alpha^2` at small angles. Whatever `AxialAero` returns must be the **body-axis** axial coefficient `C_A`, never a wind-axis `C_D(alpha)`.

This is the same choice OpenRocket makes: "The component pair that will be used as a basis for the flight simulations is the normal force and axial drag" (thesis §3.1, p. 15), and "The value of significance in the simulation is the axial drag coefficient C_A based on the choice of force components" (thesis §3.4, p. 41). OpenRocket's multiplier converts `C_D0` to `C_A` (`BDC:79`, `BDC:83-85`, `BDC:457-475`) and the normal force carries the rest.

Term-by-term reading of the user's build-up (`matlab:106-132`) against our split:

| `matlab` term | Physical origin | Where it lives in our split |
|---|---|---|
| `CD0` | zero-alpha drag | `C_A` at `alpha = 0` |
| `CNa_body * alpha^2` (`:119-120`), `CNa_body = 2 (D3/D1)^2` | body potential normal force `2 alpha` projected on the wind: `C_N sin(alpha)` | already in `C_N sin(alpha)` (nose term of `normal_force.py:160-170`) |
| `Cdc (Ap/Sref) sin^3(alpha)`, `Cdc = 0.9` (`:118-120`) | viscous cross-flow normal force `Cdc (Ap/Sref) sin^2(alpha)` (Allen-Perkins) projected on the wind | **missing today** in `C_N`; OpenRocket models it as Galejs body lift, `K = 1.1` (thesis eq. 3.26, p. 24; `SCC:41`, `SCC:178-198`) |
| `CL^2/(pi AR e) (S_F/Sref)` (`:112-116`), `e = 0.75` | fin lift tilted back by downwash = fin normal force projected on the wind | already in `C_N sin(alpha)` (fin term) — a flat fin's resultant is normal to the fin, so its "induced drag" is that projection |
| `k_roll = 0.5` (`:121-123`) | 3 fins at 120 deg, half the lift in the pitch plane | already in our fin sum `N/2` (thesis eq. 3.53) |

Consequence, at Mach 0.3, `C_D0 = 0.45`, the user's geometry (section 8.4): using (a) as `C_A` and keeping our normal force gives `C_D(wind) = 1.049` at 10 deg against 0.796 from (a) itself — a **+32 % double count**, +40 % at 15 deg. Using (a) in place of the normal force instead is not possible: (a) gives no moment and no lift, and the moment is what the rigid body needs.

**A second defect this check exposes:** at `alpha_t > 90 deg` (tail first: apogee turnover, unstable descent) `u < 0`, and the present `C_A = C_D0 > 0` makes `F_A = -q S C_A e_x` point along the motion — the "drag" accelerates the rocket. OpenRocket's multiplier changes sign above 90 deg (`BDC:470-473`), which fixes this.

## 3. Candidates and comparison

**(a) The user's MATLAB build-up** (`matlab:106-132`). The source "paper" is not named in the file (it cites "paper Eq. 12, 15, 24, 28, Fig. 44"); the terms are the classical Hoerner / Allen-Perkins / Mandell model-rocket build-up (fin `C_La` by the Helmbold-DATCOM formula, induced drag with an Oswald factor `e`, cross-flow `Cdc = 0.9`). I could not identify the paper with certainty from the file alone.

**(b) OpenRocket** — axial multiplier `C_A = f(alpha) C_D0` (`BDC:37-52`, `BDC:457-475`; thesis §3.4.7, p. 52-53) **together with** OpenRocket's nonlinear normal force (body `sin(alpha)`, Galejs body lift, fins `K1 + K2 alpha + K3 alpha^2`, fin stall 20 deg). Called (b-full) below; (b-mult) = multiplier only, keeping today's linear `C_N`.

**(c) User table only** — `TableAxialAero` `c_A(Ma, alpha)` from CFD / wind tunnel, no default model.

| Criterion | (a) user build-up | (b-mult) OR multiplier + today's linear C_N | **(b-full) OR multiplier + OR nonlinear C_N** | (c) table only |
|---|---|---|---|---|
| Physics basis | wind-axis total-drag build-up, semi-empirical (induced drag with Oswald `e`, cross-flow `Cdc`) | empirical axial multiplier (thesis: "based on experimental data") + linear Barrowman `C_N` | same multiplier; `C_N` from Barrowman/Busemann + Galejs body lift (thesis 3.19, 3.26, 3.41-3.49) | whatever produced the data |
| Quantity | **total `C_D` (wind axes)** | `C_A` (body axis) | `C_A` (body axis) | `C_A` (body axis) — must be documented as such |
| Consistent with our axial/normal split | **no** — double counts the normal force's projection (section 2) | yes | yes | yes, if the data are `C_A` |
| Alpha range | "valid up to about 10 deg" (`matlab:106`); `alpha^2` growth unbounded; no tail-first branch | 0..180 deg, sign-correct; `C_N` linear is poor above ~10 deg | 0..180 deg, sign-correct; fin stall at 20 deg (`FSC:28-29`, `FSC:231`), `sin` body terms | the table's grid; outside -> `ModelError` |
| Mach range | subsonic only: its fin `C_La` (`matlab:114`) breaks down at `Ma = 1.756` for these fins (square root of a negative) and is not valid above ~0.8 anyway | 0..3 (D4) | 0..3 (D4) | the table's grid |
| Inputs needed | geometry + `e` and `Cdc` ("CHECK" in the file) | `C_D0(Ma)` only | `C_D0(Ma)` + the geometry already in `VehicleGeometry` | the data set |
| Moment / stability effect | none (drag only) | none from drag; `C_N` linear | Galejs lift sits at the planform centroid -> CP moves aft with alpha, as in OpenRocket | none (axial only) |
| Agreement with OpenRocket (D5 default) | no | partial (`C_N` differs above a few deg) | **yes, term by term** | n/a |
| Expected precision | not validated in the file (`e`, `Cdc` marked "CHECK"); reasonable for the wind-axis increment at <= 10 deg subsonic, meaningless as `C_A` | axial part as OR; total drag low by 15-30 % at 10-15 deg (no cross-flow lift) | as OpenRocket: the large part of the drag rise (`C_N sin alpha`) rests on Barrowman/Galejs, validated in the thesis; the empirical `f(alpha)` only governs the smaller axial part | best possible, if the data are good — but no data exist today |
| Cost to implement | low, but wrong axes | lowest | medium (6 tickets) | already implemented (needs config wiring) |

Numbers behind "low by 15-30 %" and the double count: section 8.4.

## 4. Recommendation

**Adopt (b-full): OpenRocket's axial multiplier for `C_A`, plus OpenRocket's nonlinear normal force; the user table (c) keeps overriding the axial default; (a) is not used as `C_A`.**

Why this is the most precise choice available without wind-tunnel/CFD data:

1. **Correct axes.** Our loads split the force into body-axis `C_A` and `C_N` (section 2). (b) is defined in exactly these axes; (a) is a wind-axis total and would double-count the normal force's projection (+32 % at 10 deg).
2. **It contains all of (a)'s physics, in the right place.** (a)'s three alpha terms are projections of normal force; (b-full) produces them through `C_N sin(alpha)`: body potential (`2 alpha` -> `C_Na,body sin alpha`), cross-flow (`Cdc = 0.9` -> Galejs `K = 1.1`, the same Allen-Perkins law), fin lift (-> fin `C_N`). It adds what (a) lacks: the moment and CP shift of the cross-flow lift, fin stall, the tail-first branch, and validity to Mach 3 (D4).
3. **The empirical part is the small part.** At 10 deg, Mach 0.3, the drag increment of (b-full) is 0.48, of which 0.40 comes from `C_N sin(alpha)` (Barrowman/Galejs, validated in the thesis ch. 6) and only 0.08 from the empirical `f(alpha)`.
4. **It is D5's stated default** and is traceable term by term to OpenRocket source lines, so it can be cross-checked against OpenRocket runs of the same rocket.
5. **(c) is the precision ceiling** but no data exist; it stays as the override.

Two places where we deliberately do better than / differ from OpenRocket (both documented in the code and LaTeX):

- Busemann `K1, K2, K3` are evaluated in closed form; OpenRocket interpolates them linearly on a 0.1-Mach grid (`FSC:444-464`), which is off by up to 5.5 % in `K3` at Mach 1.55 (section 8.2).
- Fin normal force above 160 deg uses `min(alpha, pi - alpha, 20 deg)` (zero at 180 deg, where the flow is axial); OpenRocket uses `min(alpha, 20 deg)` (`FSC:231`), non-zero at 180 deg. Identical for `alpha_t <= 160 deg`.

## 5. Equations for implementation

Notation: `alpha = alpha_t in [0, pi]` (total angle of attack, `loads.flow_angles`); `Ma` Mach; `A_ref` reference area; all angles in radians.

### 5.1 Axial coefficient (OpenRocket multiplier)

Source: `BDC:37-52` (polynomial constraints), `BDC:457-475` (evaluation); thesis §3.4.7, p. 53. OpenRocket builds the two polynomials with `PolyInterpolator` from end conditions; the closed forms below satisfy exactly the same conditions (value 1 and slope 0 at 0; value 1.3 and slope 0 at 17 deg; value 0, slope 0, curvature 0 at 90 deg) and are therefore the same polynomials (checked numerically: ascending coefficients of the first piece `[1, 0, 10.223272, -22.970602]`).

    alpha_c = clamp(alpha, 0, pi)
    a       = alpha_c            if alpha_c <= pi/2   else  pi - alpha_c
    a*      = 17 deg = 17 pi / 180

    f(a) = 1 + 0.3 t^2 (3 - 2 t),     t = a / a*                         for a <  a*
    f(a) = 1.3 u^3 (4 - 3 u),         u = (pi/2 - a) / (pi/2 - a*)       for a* <= a <= pi/2

    C_A(Ma, alpha) =  f(a) C_D0(Ma)    if alpha_c <  pi/2
                   = -f(a) C_D0(Ma)    if alpha_c >= pi/2

`C_D0(Ma)` is the zero-alpha drag of the resolved aero model (`models.body.drag_coefficient`), unchanged. `f` is continuous with continuous slope everywhere on `[0, pi]`; `C_A` is continuous (`f(pi/2) = 0`).

### 5.2 Normal force at angle of attack (OpenRocket build-up)

Replaces `C_N = C_Na(Ma) alpha` for `BuildupLiftingAero`. Three parts, summed:

**Body potential lift** (thesis eq. 3.19, p. 22; `SCC:145`, `SCC:156-162`; OpenRocket's weight `cna * sinc(alpha)` times `alpha` = `cna sin alpha`):

    C_N,b = S_b sin(alpha),    S_b = sum_i C_Na,i   (the existing nose/transition slopes, normal_force.py:160-200)
    station of each term: X_i (existing eq. 3.28)

**Body lift (Galejs)** (thesis eq. 3.26-3.27, p. 24; `SCC:41`, `SCC:178-198`), per body component `i` (nose, tubes, transitions — tubes included, `SCC:153-154`):

    C_N,g,i = mu K (A_plan,i / A_ref) sin^2(alpha),     K = 1.1
    A_plan,i = integral over the component of 2 r(x) dx
    X_plan,i = (integral of x 2 r(x) dx) / A_plan,i          (absolute station, m aft of the nose tip)
    mu = (Ma / 0.05)^2   if Ma < 0.05 and alpha > pi/4,   else 1        (OpenRocket's apogee guard, SCC:184-194)

  Closed forms: tube `A_plan = d L`, `X_plan = start + L/2`; transition (frustum) `A_plan = (d1 + d2) L / 2`, `X_plan = start + L (d1 + 2 d2) / (3 (d1 + d2))`; nose: numerical quadrature of `shapes.radius_at` (same `scipy.integrate.quad` approach as `shapes.enclosed_volume`), `X_plan` likewise.

**Fins** (thesis eq. 3.40, p. 29; eq. 3.41-3.49, p. 30-31; `FSC:584-620`, `FSC:231`):

    alpha_s = 20 deg                                   (FSC:28-29)
    alpha_f = min(alpha, pi - alpha, alpha_s)          (FSC:587-588; also used for the CN, see section 4)

    single fin slope (C_Na)_1(Ma, alpha_f):
      Ma <= 0.9 :  (2 pi s^2 / A_ref) / (1 + sqrt(1 + (1 - Ma^2) (s^2 / (A_fin cos Gamma_c))^2))       (3.40)
      Ma >= 1.5 :  (A_fin / A_ref) (K1 + K2 alpha_f + K3 alpha_f^2)                                   (3.49)
      0.9 < Ma < 1.5 : P(Ma), section 5.3

    Busemann coefficients, gamma = 1.4, B = sqrt(Ma^2 - 1)          (3.42-3.44; FSC:454-459), closed form:
      K1 = 2 / B
      K2 = ((gamma + 1) Ma^4 - 4 B^2) / (4 B^4)
      K3 = ((gamma + 1) Ma^8 + (2 gamma^2 - 7 gamma - 5) Ma^6 + 10 (gamma + 1) Ma^4 + 8) / (6 B^7)

    fin set slope:  S_F(Ma, alpha_f) = (C_Na)_1 * (N / 2) * I(N) * K_T(B)        (existing 3.53, 3.54, 3.56; unchanged)
    C_N,F = S_F(Ma, alpha_f) * alpha_f

**Total and centre of pressure.** Write each part as `alpha` times a weight (finite at `alpha = 0`), `sinc(x) = sin(x)/x`, `sinc(0) = 1`, and `g(alpha) = alpha_f / alpha`, `g(0) = 1`:

    w_b,i = C_Na,i sinc(alpha)
    w_g,i = mu K (A_plan,i / A_ref) sin(alpha) sinc(alpha)
    w_F   = S_F(Ma, alpha_f) g(alpha)

    C_N  = alpha * (sum_i w_b,i + sum_i w_g,i + w_F)
    x_cp = (sum_i w_b,i X_i + sum_i w_g,i X_plan,i + w_F X_F(Ma)) / (sum of the weights)

  Where the weight sum is exactly 0 (only at `alpha = pi`, where `C_N = 0`), `x_cp` = its `alpha -> 0` limit (no NaN). At `alpha -> 0`: `C_N / alpha -> S_b + S_F(Ma, 0)` and `x_cp -> (sum C_Na,i X_i + S_F(Ma,0) X_F(Ma)) / (S_b + S_F(Ma,0))` — this limit **is** `normal_slope(Ma)` (section 6.2). For `alpha <= 20 deg` this equals OpenRocket exactly (OpenRocket's fin CP weight is `cna`, `FSC:232`; above the stall angle our moment-consistent weighting differs slightly from OpenRocket's — noted, not material).

`TableLiftingAero` keeps `C_N = c_n_alpha(Ma) alpha`, `x_cp = x_cp(Ma)` — a user table defines a slope only.

### 5.3 Transonic fin bridge (OpenRocket, 0.9 < Ma < 1.5)

Source: `FSC:435-442` (bounds 0.9 and 1.5, constraint layout), `FSC:606-619`. Replaces our straight line Mach 1 -> 1.5 (`normal_force.py:276-305`) **and moves the subsonic upper bound from 1.0 to 0.9**.

`P(Ma) = sum_{k=0..4} c_k Ma^k`, the quartic with five conditions (`PolyInterpolator` with value points `{0.9, 1.5}`, slope points `{0.9, 1.5}`, curvature point `{0.9}`, values `(subV, superV, subD, superD, 0)`):

    P(0.9)   = subV   = (3.40) at Ma = 0.9
    P'(0.9)  = subD   = 2 (0.9) pi s^6 / ((A_fin cos Gamma_c)^2 A_ref q (1 + q)^2),
                        q = sqrt(1 + (1 - 0.9^2) (s^2 / (A_fin cos Gamma_c))^2)            (FSC:609-611; = d(3.40)/dMa)
    P''(0.9) = 0
    P(1.5)   = superV = (A_fin / A_ref) (K1 + K2 alpha_f + K3 alpha_f^2) at Ma = 1.5         (FSC:615-616)
    P'(1.5)  = superD = -(A_fin / A_ref) 2 (1.5) / (1.5^2 - 1)^{3/2}                        (FSC:617; dK1/dMa only, as OpenRocket)

Implementation: solve the 5x5 linear system once per geometry for the four `alpha_f`-independent right-hand sides; since `P` is linear in its data, `P(Ma, alpha_f) = P_0(Ma) + (A_fin/A_ref) h(Ma) (K2(1.5) alpha_f + K3(1.5) alpha_f^2)`, where `P_0` uses `superV = (A_fin/A_ref) K1(1.5)` and `h` is the Hermite basis function with `h(1.5) = 1` and zero for the other four conditions. So the fin slope everywhere has the form

    (C_Na)_1(Ma, alpha_f) = s0(Ma) + s1(Ma) alpha_f + s2(Ma) alpha_f^2

with `s1 = s2 = 0` for `Ma <= 0.9`, `s1 = (A_fin/A_ref) K2(Ma)`, `s2 = (A_fin/A_ref) K3(Ma)` for `Ma >= 1.5`, and `s1 = (A_fin/A_ref) K2(1.5) h(Ma)`, `s2 = (A_fin/A_ref) K3(1.5) h(Ma)` between. This is what gets tabulated (section 7).

### 5.4 Fin CP shift with Mach

Source: thesis eq. 3.35-3.36, p. 27; `FSC:686-707` (`calculateCPPos`: 0.25 for `Ma <= 0.5`, the empirical formula for `Ma >= 2`, interpolation between). Replaces the fixed 25 % MAC.

    X_F(Ma) = fins.station + x_LE + c_MAC p(Ma)
    x_LE  = (X_t / 3) (c_r + 2 c_t) / (c_r + c_t)                 (first term of 3.34; X_t = fins.sweep_length, as now)
    c_MAC = (2/3) (c_r^2 + c_r c_t + c_t^2) / (c_r + c_t)          (true MAC; NOT geometry.mean_aerodynamic_chord, which is (c_r+c_t)/2)
    A     = 2 s^2 / A_fin                                          (fin aspect ratio, thesis p. 27; FSC:281)

    p(Ma) = 0.25                                     Ma <= 0.5
    p(Ma) = Q(Ma)                                    0.5 < Ma < 2
    p(Ma) = F(Ma) = (A B - 0.67) / (2 A B - 1),      Ma >= 2,   B = sqrt(Ma^2 - 1)            (3.35)
    F'(Ma) = 0.34 A Ma / (B (2 A B - 1)^2)

    Q: the quintic with Q(0.5) = 0.25, Q'(0.5) = 0, Q(2) = F(2), Q'(2) = F'(2), Q''(2) = 0, Q'''(2) = 0      (3.36)

At `p = 0.25`, `x_LE + 0.25 c_MAC` equals today's `_fin_cp_offset` exactly (its second term is `c_MAC / 4`), so subsonic results do not change.

> **Implemented as OpenRocket's current code (`RocketComponentCalc.java`, read during AD-3), not as the guards below.** The thesis quintic `Q` is the same polynomial (checked algebraically: `Q(0.5)=0.25`, `Q'(0.5)=0`, value/slope at Ma 2, `Q''=Q'''=0` at Ma 2). What current OpenRocket adds, and what the code follows: (1) the empirical (3.35) is used only for `A B >= 1`; for `A B <= 0.84` it is the constant 0.25 and between 0.84 and 1 a cubic Hermite (zero slope at 0.84, the empirical value and slope at 1), which removes the pole at `A B = 1/2`; this regularised `F` is used both for `Ma >= 2` and for the end value of `Q`; (2) with `delta = F(sqrt(3) A) - 0.25` and the normalised end slope `sigma = sqrt(3) A F'(sqrt(3) A)`: `delta <= 0` gives the constant 0.25; `sigma <= 5/3 delta` gives the quintic `Q`; otherwise `0.25 + delta [10/3 t^3 - 10/3 t^4 + t^5]^(3 sigma / (5 delta))` (`t = (Ma - 0.5)/1.5`), monotone by construction. For the user's fins (`A = 1.6`) it is the thesis quintic, so every `p(Ma)` pin of section 8.3 holds. The guard cases below change: `A = 0.5` takes the power form (end value 0.2545), `A = 0.4` is 0.25 up to `A B = 0.84` (Mach ~2.3: `p` rises above 0.25 only beyond that). `fin_cp_shift` is `"thesis quintic"`, `"monotone power form"` or `"constant below Mach 2 ..."`.

Guards of the first draft (superseded; the empirical (3.35) and the quintic misbehave for low-aspect-ratio fins; checked numerically, section 8.3):

1. If `F(2) < 0.25` (equivalently `A < 0.485`; also covers the pole `2 A B = 1`): no shift, `p = 0.25` at every Mach. Record it in the breakdown (`fin_cp_shift = "disabled: aspect ratio below 0.485"`).
2. Else, if `Q` is not non-decreasing on `[0.5, 2]` (check at construction on 1501 evenly spaced points, tolerance `1e-12`): use instead the cubic Hermite on `[0.5, 2]` with end values `0.25`, `F(2)` and end slopes `0`, `min(F'(2), 3 D)`, `D = (F(2) - 0.25) / 1.5` (Fritsch-Carlson limit: monotone by construction). Record `fin_cp_shift = "monotone cubic"`.
3. Else `Q` (OpenRocket thesis curve). Record `fin_cp_shift = "thesis quintic"`.

The current OpenRocket dev branch calls a "shared shape-preserving interpolation" (`FSC:705-706`, `transonicCPPos` in `RocketComponentCalc.java`, not downloaded): guard 2 is our equivalent. See section 12, item 1.

## 6. Interfaces, components, files

### 6.1 Data flow (unchanged shape)

```
Scenario --(scenario_models.rigid_body_from_scenario)--> RigidBodyModels
   .axial   : AxialAero      = OpenRocketAxial(C_D0)  | TableAxialAero (user c_A table, overrides)
   .lifting : LiftingAero    = BuildupLiftingAero(geometry) | TableLiftingAero (user table)

loads.total_loads
   _axial  : C_A  = rigid.axial(Ma, alpha_t)                     -> F_A along -e_x
   _normal : C_N, x_cp = rigid.lifting.normal_force(Ma, alpha_t)  -> F_N, M_N   (was c_n_alpha * alpha_t)
rigid_body._pitch_frequency : rigid.lifting.normal_slope(Ma)      (alpha -> 0 limit, unchanged)
rigid_body aux "x_cp"       : rigid.lifting.normal_force(Ma, alpha_t)[1]   (CP at the sample's alpha)
```

Both planar and 6DOF go through `loads.total_loads` (`loads.py:1-2`), so both get the change. The point mass is untouched; the rigid body's `alpha = 0` limit still equals the point mass exactly (`f(0) = 1`, Galejs and the `K2/K3` terms vanish), so `tests/analytic/test_rigid_body_analytic.py` and the point-mass limit test stay valid.

### 6.2 Contracts

`AxialAero` (`loads.py:115-118`): **unchanged** — `__call__(mach, alpha_t) -> C_A`, body axis. Its docstring states explicitly: "body-axis axial coefficient, not the wind-axis drag; the normal force carries the rest".

- New adapter `OpenRocketAxial(drag_coefficient)` in `loads.py`: `C_A = signed_multiplier(alpha_t) * C_D0(Ma)` (5.1). Becomes the scenario default (`scenario_models.py:125`).
- `BodyDragAxial` stays as the "no alpha correction" adapter (an analytic oracle for tests); its `TODO(D5)` is removed and its docstring says it is a test/analytic adapter, not the physical default.
- `TableAxialAero` (`loads.py:137-164`): unchanged numerics; docstring states the table is body-axis `C_A` (a wind-axis `C_D(alpha)` must be converted by the user, `C_A = C_D cos(alpha) - C_L sin(alpha)`).

`LiftingAero` (`models/protocols.py:96-102`): **add one method**, keep the old one.

```python
class LiftingAero(Protocol):
    def normal_slope(self, mach: np.ndarray) -> tuple[np.ndarray, np.ndarray]: ...
        # (dC_N/dalpha at alpha = 0 per rad, x_cp at alpha -> 0), as now
    def normal_force(
        self, mach: np.ndarray, alpha_t: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]: ...
        # (C_N >= 0, x_cp in m aft of the nose), both shaped like mach; alpha_t in [0, pi]
```

- `BuildupLiftingAero.normal_force`: 5.2-5.4 from the tables of section 7. `normal_slope` = the `alpha -> 0` limit of the same model (now with the 0.9-1.5 quartic bridge and the Mach-shifted fin CP).
- `TableLiftingAero.normal_force`: `(c_n_alpha(Ma) * alpha_t, x_cp(Ma))`, same Mach-range error as `normal_slope`.

### 6.3 Model module (L1) — `models/aerodynamics/openrocket/normal_force.py` and a new `axial.py`

- New `models/aerodynamics/openrocket/axial.py` (L1): `axial_multiplier(alpha_t: np.ndarray) -> np.ndarray` — the signed `+-f(a)` of 5.1, vectorized. `loads.py` (L2) imports it downward (allowed by `tools/layers.py`: models = 1, dynamics = 2).
- `normal_force.py`:
  - `_single_fin_slope_supersonic` -> returns the three Mach curves; new `busemann_coefficients(mach) -> (K1, K2, K3)` (closed form, 5.2).
  - `_single_fin_slope_all_mach` -> `fin_slope_terms(geometry, mach) -> (s0, s1, s2)` (5.3); constants `SUBSONIC_END_MACH = 0.9`, `SUPERSONIC_START_MACH = 1.5`, `FIN_STALL_ANGLE = radians(20)`.
  - `_fin_cp_offset` -> `fin_cp_fraction(geometry, mach) -> p(Ma)` plus `x_LE`, `c_MAC` helpers (5.4); the guard outcome is returned in the breakdown.
  - New `body_lift_terms(geometry) -> tuple[(name, A_plan/A_ref, X_plan), ...]` (Galejs, 5.2), Mach-independent, computed once like `body_normal_terms`.
  - `normal_force_coefficients(geometry, mach, body_terms)` keeps its return shape (the `alpha -> 0` breakdown used by RP-031 cross-checks), with the new bridge and CP. A new `normal_force_at_alpha(geometry, mach, alpha_t, terms) -> (c_n, x_cp)` evaluates 5.2 exactly (the oracle for the tabulated path).
  - Module docstring: the "Out of scope" paragraph (`normal_force.py:33-36`) and "Supersonic extension" (`normal_force.py:50-60`) rewritten; `# Implements:` labels added (section 10).
- `MAX_MACH = 3.0` and the error above it are unchanged (D4).

### 6.4 Config (user axial table, D5 "user table overrides")

`TableAxialAero` exists but is not reachable from a scenario (`scenario_models.py:125` always builds the default). Add to `config/rocket.py`, mirroring `NormalForceTable` (`rocket.py:36-57`):

```python
class AxialForceTable(ConfigModel):     # body-axis C_A, not wind-axis C_D
    refuses_unknown_keys: ClassVar[bool] = True
    mach: list[float]
    alpha_deg: list[float]              # total angle of attack, degrees, 0 <= alpha <= 180
    c_a: list[list[float]]              # c_a[i][j] at mach[i], alpha_deg[j]

class RigidBodySpec(ConfigModel):
    ...
    axial: Literal["openrocket", "table"] = "openrocket"
    axial_table: AxialForceTable | None = None      # same pairing validator as normal_force/_table
```

`scenario_models.rigid_body_from_scenario` builds `TableAxialAero(mach, radians(alpha_deg), c_a)` when `axial == "table"`, else `OpenRocketAxial(models.body.drag_coefficient)`.

### 6.5 Files touched

```
src/rocket_physics/
  models/aerodynamics/openrocket/axial.py          NEW   multiplier (5.1)
  models/aerodynamics/openrocket/normal_force.py   EDIT  K1-K3, bridge 0.9-1.5, fin CP shift, Galejs terms, at-alpha evaluation
  models/aerodynamics/lifting.py                   EDIT  normal_force(mach, alpha_t) on both adapters; tables
  models/protocols.py                              EDIT  LiftingAero.normal_force
  dynamics/loads.py                                EDIT  OpenRocketAxial; _normal uses normal_force; TODO(D5) removed
  dynamics/rigid_body.py                           EDIT  aux x_cp at the sample's alpha (line 326)
  config/rocket.py                                 EDIT  AxialForceTable, RigidBodySpec.axial/_table
  simulations/scenario_models.py                   EDIT  axial adapter selection
tests/
  unit/models/aerodynamics/test_openrocket_axial.py            NEW
  unit/models/aerodynamics/test_openrocket_normal_force.py     EDIT (bridge, K, CP shift, Galejs)
  unit/models/aerodynamics/test_lifting_aero.py                EDIT (normal_force, table error bound)
  unit/dynamics/test_loads.py                                  EDIT (wind-axis drag identity, tail-first sign)
  unit/config/... (rocket spec tests)                          EDIT (axial table pairing)
  test_model_docs.py                                           EDIT (PENDING_DOC_LABELS, section 10)
dev/docs/latex-pending/de-a5.tex                               NEW (section 10)
```

## 7. Non-functional decisions

- **Speed.** `BuildupLiftingAero` already tabulates the slope on a 30001-point Mach grid (`lifting.py:31-47`) because the build-up is slow per call. Keep that design: tabulate on the same grid the Mach-only curves `s0, s1, s2` (fin set, including `N/2 I(N) K_T(B)`), `X_F(Ma)`; body terms `S_b`, `sum C_Na,i X_i`, Galejs `G = K sum A_plan,i / A_ref`, `sum (K A_plan,i/A_ref) X_plan,i` are scalars. Per call: 4 `np.interp` + a handful of elementwise ops — same order of cost as today. No 2-D table needed because the alpha dependence is analytic.
- **Table error bound.** As for the slope today, a unit test bounds the tabulated-vs-exact error over Mach 0..3 and alpha 0..pi (target: relative error of `C_N` below `1e-6`, absolute `x_cp` below `1e-6 m`; the grid step 1e-4 makes linear-interpolation error ~1e-8 relative where the curves are smooth; the bridge ends at 0.9/1.5 and the CP ends at 0.5/2 are C1, so put them on grid points: 0.9, 1.5, 0.5, 2.0 are multiples of 1e-4 — they are).
- **Kinks kept on purpose.** `C_A` is C1 in alpha; `C_N` has a slope kink at `alpha = 20 deg` (fin stall, as OpenRocket). The integrator already handles the rail/burnout kinks; no smoothing is added (it would depart from OpenRocket).
- **Errors.** Mach outside `[0, 3]` -> `ModelError` (D4, unchanged). `alpha_t` outside `[0, pi]` is impossible from `flow_angles`; the multiplier clamps as OpenRocket does (`BDC:458`). User axial table outside its grid -> `ModelError` (unchanged, `loads.py:157-163`) — note a table that stops at, say, 10 deg will stop a flight that turns over at apogee; the error message must say so.

## 8. Reference values for tests

Computed by the architect with an independent stdlib-only re-implementation of sections 5.1-5.4 (not project code). Tests pin them with `rtol = 1e-5` unless stated; each test must also compute its own oracle from the formula where cheap (TDD: the formula in the test, the number as a regression pin).

### 8.1 Axial multiplier `f` (signed, 5.1)

| alpha, deg | 0 | 2 | 5 | 10 | 15 | 17 | 20 | 30 | 45 | 60 | 80 | 90 | 100 | 135 | 170 | 180 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| signed f | 1.000000 | 1.011480 | 1.062589 | 1.189294 | 1.288520 | 1.300000 | 1.287537 | 1.107449 | 0.654921 | 0.249670 | 0.011994 | 0.000000 | -0.011994 | -0.654921 | -1.189294 | -1.000000 |

Plus: slope of `f` is 0 at 0, 17, 90 deg (finite differences, `atol 1e-8`); `f` continuous at 17 deg from both sides; antisymmetry `f(pi - a) = -f(a)`.

### 8.2 Busemann coefficients (closed form, `gamma = 1.4`)

| Ma | K1 | K2 | K3 |
|---|---|---|---|
| 1.5 | 1.788854 | 1.144000 | 5.119797 |
| 1.55 | 1.688801 | 1.047635 | 3.857217 |
| 2.0 | 1.154701 | 0.733333 | 1.105091 |
| 2.5 | 0.872872 | 0.659864 | 0.980908 |
| 3.0 | 0.707107 | 0.634375 | 1.124060 |

OpenRocket's 0.1-step linear table differs from these by (K1, K2, K3) = (0.37 %, 1.1 %, 5.5 %) at Ma 1.55, (0.12 %, 0.12 %, 0.6 %) at 2.05, (0.04 %, 0.01 %, 0.02 %) at 2.95 — the reason we use the closed form.

### 8.3 Test rocket "U" (the user's `cd_mach_03_same.m` geometry)

`VehicleGeometry`: nose `haack`, parameter 0, length 0.30, base 0.08; forward tube 0.08 x 1.3221 m; no transitions; fins count 3, root 0.10, tip 0.10, semispan 0.08, sweep_length 0.0577, station 1.5221 (root leading edge flush with the base), thickness 0.0025, square. Derived: `A_ref = 5.026548e-3`, `A_fin = 0.008`, fin aspect ratio `A = 1.6`, `Gamma_c = 35.8010 deg`, `K_T(B) = 4/3`, `I(3) = 1`, `c_MAC = 0.1`, `x_LE = 0.028850`. Body: nose `C_Na = 2`, `X = 0.150000` (3.28), Galejs nose `A_plan/A_ref = 3.109341`, `X_plan = 0.185905`; tube `A_plan/A_ref = 21.041875`, `X_plan = 0.961050`.

Single-fin slope `(C_Na)_1` (5.2/5.3):

| Ma | alpha_f = 0 | alpha_f = 10 deg | today's code (alpha = 0) |
|---|---|---|---|
| 0.5 | 3.45546 | 3.45546 | 3.45546 |
| 0.9 | 3.83048 | 3.83048 | 3.83048 |
| 1.0 | 3.95906 | 3.96823 | 4.00000 |
| 1.2 | 3.87258 | 4.04946 | 3.53882 |
| 1.5 | 2.84705 | 3.41304 | 2.84705 |
| 2.0 | 1.83776 | 2.09504 | 1.83776 |
| 3.0 | 1.12540 | 1.35611 | 1.12540 |

Also: `subD = P'(0.9) = 1.4753911` (matches a central difference of (3.40)); `P` is C1 at 0.9 and 1.5, C2 at 0.9 (finite differences).

Fin CP fraction `p(Ma)` for `A = 1.6` (thesis quintic branch, monotone): 0.5: 0.250000, 0.75: 0.286696, 1.0: 0.352197, 1.5: 0.439424, 2.0: 0.462576, 2.5: 0.473153, 3.0: 0.478885. `X_F(Ma) = 1.5221 + 0.028850 + 0.1 p(Ma)`. At `p = 0.25`, `X_F = 1.575950` = today's `_fin_station`.

Guard cases (`p` on `[0.5, 2]`): `A = 0.5`: `F(2) = 0.26778`, the quintic dips to 0.0755 (not monotone) -> monotone-cubic branch; `A = 1.0`, `2.0`, `4.0`: quintic monotone, `F(2)` = 0.43101, 0.47132, 0.48678; `A = 0.4`: `F(2) < 0.25` -> shift disabled.

Normal force `C_N` and `x_cp` of the whole rocket (5.2, b-full):

| Ma | alpha, deg | C_N | x_cp, m | S_F (fin set) |
|---|---|---|---|---|
| 0.3 | 0 (limit) | 0 (slope 8.742275) | 1.249731 | 6.742275 |
| 0.3 | 5 | 0.964487 | 1.168702 | 6.742275 |
| 0.3 | 10 | 2.325119 | 1.116726 | 6.742275 |
| 0.3 | 30 | 9.995083 | 0.958380 | 6.742275 |
| 0.3 | 170 | 2.325119 | 1.116726 | 6.742275 |
| 0.95 | 10 | 2.510766 | 1.155519 | 7.805959 |
| 1.2 | 10 | 2.561897 | 1.167323 | 8.098913 |
| 2.0 | 0 (limit) | 0 (slope 5.675526) | 1.087226 | 3.675526 |
| 2.0 | 10 | 1.879677 | 1.016170 | 4.190086 |
| 3.0 | 10 | 1.621740 | 0.924233 | 2.712213 |

(The CP moves forward with alpha: the Galejs lift of the long body sits at its planform centroid, ~0.89 m. This is OpenRocket's behaviour — thesis ch. 2, stability discussion: "the CP typically moves upwards as the angle of attack increases" — and it reduces the stability margin at high alpha; flag it in the user-facing notes.)

### 8.4 Drag at alpha, rocket U, Ma = 0.3, `C_D0 = 0.45` (illustrative)

| alpha, deg | (a) C_D (wind) | (a) roll-corr. | (b-mult) C_A | (b-mult) C_D wind, linear C_N | **(b-full) C_D wind** | (a) used as C_A, wind C_D (double count) |
|---|---|---|---|---|---|---|
| 2 | 0.4602 | 0.4568 | 0.4552 | 0.4655 | 0.4667 | 0.4706 |
| 5 | 0.5225 | 0.5011 | 0.4782 | 0.5428 | 0.5604 | 0.5870 |
| 10 | 0.7963 | 0.7105 | 0.5352 | 0.7920 | 0.9308 | 1.0491 |
| 15 | 1.3498 | 1.1569 | 0.5798 | 1.1524 | 1.6115 | 1.8962 |
| 20 | 2.2494 | 1.9064 | 0.5794 | 1.5882 | 2.6462 | 3.1575 |

(a) and (b-full) agree in shape; (b-full) is higher mainly because OpenRocket's cross-flow constant is 1.1 against (a)'s 0.9 and because (a) under-counts fin lift (its fin `C_La = 2.11` per rad on fin area is lower than Barrowman's). A loads-level test asserts the identity `C_D(wind) = C_A cos(alpha) + C_N sin(alpha)` from `LoadsBreakdown.terms["axial"]`/`["normal"]` projected on `-v_rel/|v_rel|`, and the (b-full) column at 5 and 10 deg (`rtol 1e-4`, rocket U, `C_D0 = 0.45` constant).

## 9. Tickets

All tickets: TDD (`tdd` skill) — tests first, then code; gate `uv run pytest`, `uv run pytest tests/test_model_docs.py`, `uv run ruff check .`, `uv run ruff format --check .`. Existing tests that pin the old linear 1.0-1.5 bridge (`test_openrocket_normal_force.py:368-380`, `test_fin_slope_is_continuous_across_the_transonic_bridge`) or `C_A = C_D0` at `alpha != 0` are **updated, not deleted**, with a one-line comment citing this document. Validation suites (`uv run pytest -m validation`, `-m crosscheck`) are re-run in AD-5 and any pinned-number change is reported to the orchestrator with old/new values.

### [AD-1] Axial multiplier model + LaTeX/labels
- **Module/boundaries:** `src/rocket_physics/models/aerodynamics/openrocket/axial.py` (new), `tests/unit/models/aerodynamics/test_openrocket_axial.py` (new), `dev/docs/latex-pending/de-a5.tex` (new), `dev/docs/latex-pending/de-a2.tex`, `dev/docs/latex-pending/de-a3.tex`, `tests/test_model_docs.py` (`PENDING_DOC_LABELS` only)
- **Assignee:** developer
- **depends_on:** []
- **parallel_safe:** true
- **Spec slice:** this doc §5.1, §8.1, §10.

`axial_multiplier(alpha_t: np.ndarray) -> np.ndarray`, vectorized, signed (5.1), `# Implements: eq:aero:axial-multiplier`. Tests: the §8.1 table; slope 0 at 0/17/90 deg; continuity at 17 deg; `f(pi - a) = -f(a)`; clamping of `alpha < 0` / `> pi` (as `BDC:458`). Write `de-a5.tex` from §10 and apply the two replacements to `de-a2.tex`/`de-a3.tex` listed there; add every new label of §10 to `PENDING_DOC_LABELS` under a `# DE-A5 (equations in dev/docs/latex-pending/de-a5.tex)` comment (labels pending without code yet are allowed by `test_the_real_docs_models_tree_matches_the_real_src_models_tree`, which only subtracts).

### [AD-2] Fin slope: Busemann K1-K3 and OpenRocket transonic bridge
- **Module/boundaries:** `src/rocket_physics/models/aerodynamics/openrocket/normal_force.py`, `tests/unit/models/aerodynamics/test_openrocket_normal_force.py`, `tests/unit/models/aerodynamics/test_qa_rp027_normal_force_independent.py` (only if it pins the bridge)
- **Assignee:** developer
- **depends_on:** []
- **parallel_safe:** true
- **Spec slice:** §5.2 "Fins", §5.3, §8.2, §8.3 single-fin table.

`busemann_coefficients(mach)`; `fin_slope_terms(geometry, mach) -> (s0, s1, s2)` for the **fin set** (includes `N/2 I(N) K_T(B)`); `SUBSONIC_END_MACH = 0.9`; the quartic of §5.3 solved once per geometry (5x5 `np.linalg.solve`, or closed-form Hermite basis — developer's choice, same numbers). `normal_force_coefficients` (alpha -> 0) uses `s0`. Labels: `eq:aero:busemann`, `eq:aero:fin-cna-transonic`, `eq:aero:fin-cna-supersonic` (content updated). Tests: §8.2 table; §8.3 single-fin table (both alpha columns); `P` value/slope continuity at 0.9 and 1.5, `P'' (0.9) = 0`; `MAX_MACH` error unchanged; the rocket in the existing tests keeps its subsonic values bit-for-bit below Mach 0.9.

### [AD-3] Fin CP shift with Mach
- **Module/boundaries:** `src/rocket_physics/models/aerodynamics/openrocket/normal_force.py`, `tests/unit/models/aerodynamics/test_openrocket_normal_force.py`
- **Assignee:** developer
- **depends_on:** [AD-2]
- **parallel_safe:** false
- **Spec slice:** §5.4, §8.3 (`p(Ma)`, guard cases).

`fin_cp_fraction(geometry, mach)` with the three guard branches and the branch name exposed on `NormalForceBreakdown` (new field `fin_cp_shift: str`); fin station uses true `c_MAC` (not `geometry.mean_aerodynamic_chord`). Label `eq:aero:fin-cp-mach`. Tests: §8.3 `p` values; `p = 0.25` and `X_F` = old value for `Ma <= 0.5`; C1 at 0.5 and C3 at 2 for the quintic branch (finite differences); monotone-cubic branch for `A = 0.5` (non-decreasing, ends 0.25 and `F(2)`); disabled branch for `A = 0.4`; a trapezoidal (`c_t != c_r`) case where `c_MAC != (c_r + c_t)/2` to catch the wrong-MAC trap.

### [AD-4] Normal force at angle of attack (body sin, Galejs, fin stall) and the `LiftingAero.normal_force` contract
- **Module/boundaries:** `src/rocket_physics/models/aerodynamics/openrocket/normal_force.py`, `src/rocket_physics/models/aerodynamics/lifting.py`, `src/rocket_physics/models/protocols.py`, `tests/unit/models/aerodynamics/test_lifting_aero.py`, `tests/unit/models/aerodynamics/test_openrocket_normal_force.py`
- **Assignee:** developer
- **depends_on:** [AD-2, AD-3]
- **parallel_safe:** false
- **Spec slice:** §5.2 (all), §6.2, §6.3, §7 (speed, table error bound), §8.3 `C_N`/`x_cp` table.

`body_lift_terms(geometry)`; `normal_force_at_alpha(geometry, mach, alpha_t, ...)` (exact); `LiftingAero.normal_force` on the protocol and both adapters; `BuildupLiftingAero` tabulates `s0, s1, s2, X_F` on the existing grid. Labels `eq:aero:body-lift`, `eq:aero:normal-force-alpha`. Tests: §8.3 `C_N`/`x_cp` table (exact path `rtol 1e-6`, tabulated path within the §7 bound); `alpha -> 0` limit equals `normal_slope` (`C_N / alpha` and `x_cp`, at `alpha = 1e-9`); `alpha = pi` gives `C_N = 0` and a finite `x_cp`; symmetry `C_N(pi - a) = C_N(a)`; stall kink at 20 deg (fin part constant in `alpha_f` above); Galejs apogee guard (`Ma = 0.02`, `alpha = 60 deg` -> body-lift weight times `(0.02/0.05)^2`); tube Galejs closed form vs quadrature; `TableLiftingAero.normal_force = c_n_alpha * alpha`.

### [AD-5] Loads integration: axial default, normal force at alpha, aux CP
- **Module/boundaries:** `src/rocket_physics/dynamics/loads.py`, `src/rocket_physics/dynamics/rigid_body.py`, `src/rocket_physics/simulations/scenario_models.py`, `tests/unit/dynamics/test_loads.py`, `tests/unit/simulations/test_flight_planar.py`, `tests/unit/simulations/test_flight_6dof.py` (only pins that change)
- **Assignee:** developer
- **depends_on:** [AD-1, AD-4]
- **parallel_safe:** false
- **Spec slice:** §2, §6.1, §6.2, §8.4.

`OpenRocketAxial(drag_coefficient)` in `loads.py` (`C_A = axial_multiplier(alpha_t) * C_D0(Ma)`); `BodyDragAxial` kept as the no-correction adapter, `TODO(D5)` and the module-docstring TODO removed; `AxialAero`/`TableAxialAero` docstrings say "body-axis `C_A`". `_normal` takes `(c_n, x_cp) = rigid.lifting.normal_force(mach, flow.alpha_t)` (no more `c_n_alpha * alpha_t`). `rigid_body.py:326` aux `x_cp` from `normal_force(loads.mach, loads.flow.alpha_t)`; `_pitch_frequency` keeps `normal_slope`. `scenario_models.py:125` default -> `OpenRocketAxial`. Tests: wind-axis identity and §8.4 (b-full) values at 5/10 deg; **tail-first sign test** (`u < 0`, `alpha_t = 170 deg`: `F_A` along `+x_b`, i.e. opposing the motion); point-mass limit at `alpha = 0` still exact; planar and 6DOF smoke runs unchanged at zero wind (alpha stays ~0) within existing tolerances. Re-run `-m validation` and `-m crosscheck`; report pin changes.

### [AD-6] Scenario config: user axial table
- **Module/boundaries:** `src/rocket_physics/config/rocket.py`, `src/rocket_physics/simulations/scenario_models.py`, `tests/unit/config/test_rigid_body.py`, `tests/unit/simulations/test_flight_scenario.py`
- **Assignee:** developer
- **depends_on:** [AD-5]
- **parallel_safe:** false
- **Spec slice:** §6.4, §7 "Errors".

`AxialForceTable` + `RigidBodySpec.axial` / `axial_table` with the same pairing validator style as `normal_force` (`rocket.py:73-82`): `alpha_deg` within `[0, 180]`, strictly increasing, `c_a` shape `(len(mach), len(alpha_deg))`, at least 2x2. `scenario_models` builds `TableAxialAero` (degrees -> radians) when `axial = "table"`. The `ModelError` message of `TableAxialAero` adds: "a flight that turns over at apogee needs alpha up to 180 deg". Tests: validators; a scenario with a table runs and its axial force matches the table bilinear value at a sample; the default scenario builds `OpenRocketAxial`.

Order: AD-1 and AD-2 in parallel -> AD-3 -> AD-4 -> AD-5 -> AD-6. After AD-5: `readme-keeper` audit (public behaviour change: drag now depends on alpha), and the input-plot dashboard (aerodynamics page) should gain `f(alpha)` and `C_N(alpha)` at a few Mach numbers — a separate ticket for whoever owns the input plots.

## 10. LaTeX to add

Target: `dev/docs/latex-pending/de-a5.tex` (new). Labels new: `eq:aero:axial-multiplier`, `eq:aero:busemann`, `eq:aero:fin-cna-transonic`, `eq:aero:fin-cp-mach`, `eq:aero:body-lift`, `eq:aero:normal-force-alpha`. Labels whose content is **replaced** (same label, so code citations stay valid): `eq:aero:fin-cna-supersonic` in `de-a2.tex`, `eq:aero:normal-force` and `eq:aero:normal-moment` in `de-a3.tex`.

```latex
% DE-A5: drag at angle of attack (decision D5) and the OpenRocket normal force at angle of
% attack and supersonic Mach. To be merged into models/aerodynamics.tex with the LaTeX rework.
% Sources: Niskanen (2009) thesis; OpenRocket BarrowmanDragCalculator, FinSetCalc,
% SymmetricComponentCalc. See dev/docs/architecture-alpha-drag.md.

% --- aerodynamics.tex: force components ---
The aerodynamic force is split into the axial force along the body axis and the normal force
perpendicular to it. The drag along the relative wind is not modelled separately; it follows
from the two components,
\[
  C_D = C_A \cos\alpha_t + C_N \sin\alpha_t , \qquad C_L = C_N \cos\alpha_t - C_A \sin\alpha_t ,
\]
so the rise of drag with angle of attack comes mostly from the normal force. A user table of
the axial coefficient must therefore hold $C_A$, not the wind-axis $C_D$.

% --- axial coefficient ---
Axial coefficient from the zero-angle drag (OpenRocket's empirical scaling, thesis §3.4.7),
with $\bar\alpha = \alpha_t$ for $\alpha_t \le \pi/2$, $\bar\alpha = \pi - \alpha_t$ otherwise,
and $\alpha^\ast = 17^\circ$:
\begin{equation}\label{eq:aero:axial-multiplier}
  C_A(\mathit{Ma}, \alpha_t) = \operatorname{sgn}\!\left(\tfrac{\pi}{2} - \alpha_t\right) f(\bar\alpha)\, C_{D0}(\mathit{Ma}),
  \qquad
  f(\bar\alpha) =
  \begin{cases}
    1 + 0.3\, t^2 (3 - 2t), & t = \bar\alpha / \alpha^\ast,\ \bar\alpha < \alpha^\ast \\[2pt]
    1.3\, u^3 (4 - 3u), & u = \dfrac{\pi/2 - \bar\alpha}{\pi/2 - \alpha^\ast},\ \alpha^\ast \le \bar\alpha \le \pi/2
  \end{cases}
\end{equation}
$f$ rises from 1 to 1.3 at $17^\circ$ and falls to 0 at $90^\circ$ with zero slope at all three
points; above $90^\circ$ (tail first) the axial force changes sign and still opposes the motion.

% --- normal force at angle of attack ---
Body lift of each body component $i$ (Galejs, thesis eq. 3.26--3.27), $K = 1.1$, planform area
$A_{plan,i} = \int 2 r(x)\,dx$ acting at its centroid $X_{plan,i}$:
\begin{equation}\label{eq:aero:body-lift}
  C_{N,g,i} = \mu\, K\, \frac{A_{plan,i}}{A_{ref}} \sin^2\alpha_t , \qquad
  X_{plan,i} = \frac{\int x\, 2 r(x)\,dx}{A_{plan,i}} , \qquad
  \mu = \begin{cases} (\mathit{Ma}/0.05)^2 & \mathit{Ma} < 0.05,\ \alpha_t > \pi/4 \\ 1 & \text{otherwise} \end{cases}
\end{equation}
Fin angle with stall at $\alpha_s = 20^\circ$: $\alpha_f = \min(\alpha_t, \pi - \alpha_t, \alpha_s)$.
The normal force and its centre of pressure, with the body slopes $C_{N\alpha,i}$ at stations $X_i$
(eq.~\ref{eq:aero:cna-component}, \ref{eq:aero:cp-component}) and the fin-set slope
$C_{N\alpha,F}(\mathit{Ma}, \alpha_f)$ at $X_F(\mathit{Ma})$:
\begin{equation}\label{eq:aero:normal-force-alpha}
  C_N = \sum_i C_{N\alpha,i} \sin\alpha_t + \sum_i C_{N,g,i} + C_{N\alpha,F}\, \alpha_f , \qquad
  x_{cp} = \frac{\sum_i C_{N\alpha,i} X_i \sin\alpha_t + \sum_i C_{N,g,i} X_{plan,i} + C_{N\alpha,F}\, \alpha_f\, X_F}{C_N}
\end{equation}
At $\alpha_t \to 0$, $x_{cp}$ tends to the slope-weighted mean of eq.~\ref{eq:aero:cna-sum}.

% --- fin slope, supersonic (REPLACES eq:aero:fin-cna-supersonic in de-a2.tex) ---
Supersonic single-fin slope (Busemann third-order theory, thesis eq. 3.41--3.49), for $\mathit{Ma} \ge 1.5$:
\begin{equation}\label{eq:aero:fin-cna-supersonic}
  (C_{N\alpha})_1 = \frac{A_{fin}}{A_{ref}} \left( K_1 + K_2\, \alpha_f + K_3\, \alpha_f^2 \right)
\end{equation}
\begin{equation}\label{eq:aero:busemann}
  K_1 = \frac{2}{B}, \quad
  K_2 = \frac{(\gamma + 1)\mathit{Ma}^4 - 4 B^2}{4 B^4}, \quad
  K_3 = \frac{(\gamma + 1)\mathit{Ma}^8 + (2\gamma^2 - 7\gamma - 5)\mathit{Ma}^6 + 10(\gamma + 1)\mathit{Ma}^4 + 8}{6 B^7},
  \quad B = \sqrt{\mathit{Ma}^2 - 1},\ \gamma = 1.4
\end{equation}
Between $\mathit{Ma} = 0.9$ and $1.5$ the slope is the quartic $P(\mathit{Ma})$ that joins the
subsonic slope (eq.~\ref{eq:aero:fin-cna}) and the supersonic one (OpenRocket's transonic interpolation):
\begin{equation}\label{eq:aero:fin-cna-transonic}
  P(0.9) = (C_{N\alpha})_1^{sub}(0.9),\ \
  P'(0.9) = \frac{d (C_{N\alpha})_1^{sub}}{d\mathit{Ma}}(0.9),\ \
  P''(0.9) = 0,\ \
  P(1.5) = (C_{N\alpha})_1^{sup}(1.5, \alpha_f),\ \
  P'(1.5) = -\frac{A_{fin}}{A_{ref}} \frac{2 \cdot 1.5}{(1.5^2 - 1)^{3/2}}
\end{equation}

% --- fin CP shift with Mach ---
The fin centre of pressure lies at the fraction $p(\mathit{Ma})$ of the mean aerodynamic chord
$c_{MAC} = \tfrac{2}{3}(c_r^2 + c_r c_t + c_t^2)/(c_r + c_t)$, behind its leading edge
$x_{LE} = \tfrac{X_t}{3}(c_r + 2 c_t)/(c_r + c_t)$; $A = 2 s^2 / A_{fin}$ (thesis eq. 3.35--3.36):
\begin{equation}\label{eq:aero:fin-cp-mach}
  X_F = x_{fin} + x_{LE} + c_{MAC}\, p(\mathit{Ma}), \qquad
  p(\mathit{Ma}) =
  \begin{cases}
    0.25, & \mathit{Ma} \le 0.5 \\
    Q(\mathit{Ma}), & 0.5 < \mathit{Ma} < 2 \\
    \dfrac{A B - 0.67}{2 A B - 1}, & \mathit{Ma} \ge 2
  \end{cases}
\end{equation}
$Q$ is the quintic with $Q(0.5) = 0.25$, $Q'(0.5) = 0$, and value, slope, $Q'' = Q''' = 0$
matching at $\mathit{Ma} = 2$. If $Q$ is not monotone on $[0.5, 2]$, a monotone cubic Hermite
(end slopes $0$ and $\min(F'(2), 3D)$, $D = (F(2) - 0.25)/1.5$) is used; if $F(2) < 0.25$
($A < 0.485$) the fin CP stays at $p = 0.25$.

% --- de-a3.tex replacements (same labels) ---
\begin{equation}\label{eq:aero:normal-force}
  \mathbf F_N = -q S\, C_N(\mathit{Ma}, \alpha_t)\, \hat{\mathbf e}_\perp
\end{equation}
\begin{equation}\label{eq:aero:normal-moment}
  \mathbf M_N = \mathbf r_{cp} \times \mathbf F_N, \qquad \mathbf r_{cp} = (x_{cg} - x_{cp}(\mathit{Ma}, \alpha_t))\,\mathbf e_x
\end{equation}
```

In `de-a3.tex`, the sentence introducing `eq:aero:axial` gets: "`C_A` is the body-axis coefficient of eq. `eq:aero:axial-multiplier` (or a user table of `C_A`)". The replaced `eq:aero:fin-cna-supersonic` block in `de-a2.tex` is deleted there (it now lives in `de-a5.tex`; one definition per label). The `Implements:` citations: `axial.py` -> `eq:aero:axial-multiplier`; `normal_force.py` -> `eq:aero:busemann`, `eq:aero:fin-cna-transonic`, `eq:aero:fin-cp-mach`, `eq:aero:body-lift`, `eq:aero:normal-force-alpha`; `loads.py` keeps its current list.

## 11. Rejected options

| Option | Why rejected |
|---|---|
| (a) user build-up as `C_A` | wind-axis quantity in a body-axis slot: double counts `C_N sin(alpha)` (+32 % at 10 deg); subsonic only (its fin `C_La` fails at Ma 1.756 for these fins), violates D4 |
| (a) converted to body axes (`C_A = C_D cos - C_L sin`) | needs a lift model consistent with our `C_N`; once that exists, the conversion reproduces (b-full) with less tested constants (`e = 0.75`, `Cdc = 0.9` both "CHECK" in the file) |
| (b-mult) multiplier only, linear `C_N` | misses the cross-flow body lift: total drag low by 15 % at 10 deg and 29 % at 15 deg against (b-full); no CP shift with alpha |
| (c) table only, no default | no data exist; D5 requires a default |
| OpenRocket's linear K-table | up to 5.5 % error in `K3` near Ma 1.5; the closed form costs nothing (it is tabulated once on our 1e-4 grid) |
| Keep our 1.0-1.5 straight bridge | not OpenRocket's (D4 asks for OpenRocket curves), kinks the slope at both ends, 9 % below OpenRocket at Ma 1.2 |
| 2-D `(Ma, alpha)` table inside `BuildupLiftingAero` | unnecessary: alpha enters analytically through three Mach curves; a 2-D grid would cost memory and add interpolation error in alpha |

## 12. Risks and open items

1. **(Settled in AD-3: `RocketComponentCalc.java` was read; see the note under 5.4. The text below is the original open item.)** **Fin CP transonic interpolation in the current OpenRocket.** OpenRocket's dev branch replaced the thesis quintic by a "shared shape-preserving interpolation" in `RocketComponentCalc.java` (not downloaded; `FSC:705-706`). Our guard 2 (monotone cubic) is equivalent in intent, not necessarily in numbers. For a bit-level match, fetch `core/src/main/java/info/openrocket/core/aerodynamics/barrowman/RocketComponentCalc.java` from the OpenRocket GitHub repo and compare `transonicCPPos`/`supersonicCPPos` with §5.4 before AD-3 closes; for the user's fins (`A = 1.6`) the thesis quintic is monotone, so the difference only matters for low-aspect-ratio fins.
2. **OpenRocket version drift.** The downloaded source is a newer dev version (NACA Report 1307 fin-body interference, `FSC:163-209`); our fin-body interference stays the classical `K_T(B)` (3.56). Out of scope here; a cross-check against an OpenRocket release will differ by that term (a few % in fin `C_N`).
3. **CP moves forward with alpha** (Galejs lift at the planform centroid; §8.3: rocket U at Ma 0.3 goes from 1.250 m to 1.117 m at 10 deg). Correct per OpenRocket, but it lowers the stability margin of long rockets at high alpha; the 6DOF results of a gusty case will change. Tell the user.
4. **Changed pinned numbers.** Planar/6DOF regression pins at non-zero alpha and the 6DOF-to-planar reduction / EKF validation suites can move. AD-5 reports every change; none should move at zero wind.
5. **User table range.** A `C_A` table that stops at small alpha raises `ModelError` at apogee turnover (by design, D4/D5 style "no clamping"). Users need tables to 180 deg or must expect the error; the message says so (AD-6).
6. **Source files are temporary.** The OpenRocket copies and the thesis PDF lived in the session scratchpad and were already cleared during this work; every formula needed is transcribed in §5 with its source line/page, so implementation does not depend on them. If the orchestrator wants them archived, re-download into a git-ignored folder.


