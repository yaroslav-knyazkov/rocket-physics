# OpenRocket aerodynamics port — extraction, source mapping and integration proposal

## Кратко (RU)

- Документ — разбор метода OpenRocket (диссертация Нисканена, `temporary/techdoc.pdf`) по
  сопротивлению и нормальной силе, сверка шести MATLAB-файлов пользователя с первоисточником
  (постраничные ссылки) и три варианта встраивания в проект. Кода не пишется, `aerodynamics.tex`
  не правится — это предложение к утверждению.
- **Главная находка:** по подъёмной силе метод OpenRocket — это и есть метод Барроумена плюс шесть
  расширений (β по Маху, `sin α/α`, подъём корпуса по Галейсу, точный ЦД каждого элемента,
  интерференция многих перьев, сверхзвук). А LIFT-файлы пользователя — чистый классический
  Барроумен без единого расширения, то есть **ровно то, что уже считает `barrowman.py`**, минус
  члены переходов диаметра. «Заменить Барроумена на OpenRocket» в части подъёмной силы — не
  осмысленная постановка.
- По сопротивлению выигрыш реальный и большой: сейчас `C_X0` — константа, а метод даёт полную
  зависимость от Маха (трансзвуковой рост волнового сопротивления носа, донное сопротивление,
  передняя кромка перьев, сжимаемость трения).
- Переходы диаметра трактуются **несимметрично**: расширение (flare) считается как носовой конус с
  опорной площадью по разности сечений; сужение (boattail) — по донному сопротивлению с
  коэффициентом от γ = l/(d1−d2). Подъёмная сила — одна формула со знаком.
- Расхождения MATLAB и первоисточника (§6): блок Маха 0.1–0.7 — вообще другой метод (Хёрнер/
  Мандел), блок по углу атаки не имеет аналога в диссертации вовсе, таблицы Stoney не печатаются в
  источнике и непроверяемы, множитель 0.82 применён не к той форме носа, сглаживание по Маху
  придумано, drag и lift отнесены к **разным опорным площадям** для одной и той же ракеты, а имена
  двух DRAG-файлов перепутаны местами относительно содержимого.
- Рекомендация по D7: сопротивление делать сейчас; `C_Na`/`x_cp` считать сейчас (они уже и так
  считаются и в силы не идут), но только как диагностику; всё, что умножается на α, — в M2.
  Запас устойчивости достижим на M1, но упирается не в D7, а в незакодированный `x_cm(t)`.
- Рекомендуемый вариант встраивания — **C**: отдельный чистый подпакет-источник
  `models/aerodynamics/openrocket/`, который отдаёт таблицу `C_X0(Ma)` в уже существующий
  `TabulatedAero` и пару `(C_Na, x_cp)` в `LinearizedAero`. Без изменения протоколов и реестра.

## Table of contents

- [0. Sources and provenance](#0-sources-and-provenance)
- [1. Notation bridge](#1-notation-bridge)
- [2. Drag: the OpenRocket component build-up](#2-drag-the-openrocket-component-build-up)
- [3. Normal force / lift: extended Barrowman](#3-normal-force--lift-extended-barrowman)
- [4. Diameter transitions: shoulders vs boattails](#4-diameter-transitions-shoulders-vs-boattails)
- [5. MATLAB -> techdoc equation mapping](#5-matlab---techdoc-equation-mapping)
- [6. MATLAB findings that do NOT trace to the techdoc](#6-matlab-findings-that-do-not-trace-to-the-techdoc)
- [7. Current code reality (verified, not trusted from markers)](#7-current-code-reality-verified-not-trusted-from-markers)
- [8. D7 scope: drag half vs lift half](#8-d7-scope-drag-half-vs-lift-half)
- [9. Integration options A / B / C](#9-integration-options-a--b--c)
- [10. Open questions for the user](#10-open-questions-for-the-user)

## 0. Sources and provenance

**Primary source.** `temporary/techdoc.pdf` is confirmed to be Sampo Niskanen, *Development of an
Open Source model rocket simulation software* (M.Sc. thesis, Helsinki University of Technology),
the document OpenRocket's own aerodynamics is built on. Chapter 3 "Aerodynamic properties of model
rockets" carries the whole method; Appendix B carries the transonic nose-cone wave drag.

**Page citation convention used below.** `techdoc p.NN (PDF NN+9)` — the PDF front matter adds a
constant offset of 9. Thesis p.41 = PDF page 50, and so on. Equation numbers (3.77), (B.9) etc. are
the thesis's own and are the stable key; page numbers are a convenience.

**Sections read in full for this proposal** (nothing else was read, by design):

| Thesis | PDF | Content |
|---|---|---|
| §3.1.2–3.1.4, p.18–20 | 27–29 | velocity regions, Re, `beta`, Prandtl factor, coordinate system |
| §3.2–3.2.1, p.21–24 | 30–33 | body-component `C_Na`/`C_ma`/CP, Galejs body lift |
| §3.2.2, p.25–34 | 34–43 | fin CP, single-fin `C_Na` sub/supersonic, multi-fin, fin–body interference |
| §3.2.3, p.35 | 44 | pitch damping |
| §3.4–3.4.7, p.41–53 | 50–62 | the entire drag build-up |
| App. B.1–B.5, p.108–112 | 117–121 | transonic/supersonic nose-cone wave drag |

**Secondary material.** Six MATLAB files under `temporary/DRAG/` and `temporary/LIFT/`. These are
*not* a single consistent implementation of the techdoc — see §5 and §6. Each DRAG file contains
two distinct blocks: an **original block** (Mach 0.1–0.7) that is a different method entirely, and
a block explicitly headed `%% ADDED BY CLAUDE: OpenRocket method` (Mach 0.1–1.3, plus a later
supersonic 1.3–3.0 extension) that does follow the techdoc. The LIFT files are a third thing again
(plain classical Barrowman). Treat the three as three different provenances, not one.

## 1. Notation bridge

The project's `aerodynamics.tex` and the techdoc name the same quantities differently. Any port
must translate once, at the boundary, and then stay in project notation.

| Quantity | `aerodynamics.tex` | techdoc | Note |
|---|---|---|---|
| Mach number | `\mathit{Ma}` | `M` (3.11) | |
| Reynolds number | *(not yet named)* | `R` (3.12) | new nomenclature entry needed |
| compressibility parameter | *(not present)* | `beta = sqrt(|M^2-1|)` (3.13) | new |
| reference area | `S_ref` | `A_ref` | same thing |
| reference diameter | `d_ref` | `d` | same thing |
| dynamic pressure | `\bar q` | `1/2 rho v_0^2` | same thing |
| axial force coefficient | `C_X` | `C_A` | **same thing**; techdoc also keeps a separate `C_D` (total drag, along the flight path). At `alpha = 0`, `C_D0 = C_A0`, which is the only case M1 ever sees. |
| transverse force coefficient slope | `C_{Z_alpha}` | `C_{N_alpha}` | **same thing**, same rocketry sign convention |
| centre of pressure station | `x_cp` | `X` | both measured aft from the nose tip |
| static margin | `SM` | stability in calibers | same |
| vehicle fineness ratio | *(not named)* | `f_B = L/d` | new |
| nose fineness ratio | *(not named)* | `f_N` | new |
| fin midchord sweep angle | *(not named)* | `Gamma_c` | new |
| fin leading-edge sweep angle | *(not named)* | `Gamma_L` | new |

Sign conventions agree: the techdoc is a rocketry source (§3.2 is Barrowman's own frame, origin at
the nose tip, positive `x` aft), which is exactly what `aerodynamics.tex` lines 210–220 says a
rocketry-convention source needs — **no negation on the way in**.

The techdoc's per-component coefficients carry a `•` subscript meaning "referenced to that
component's own frontal area"; conversion to the vehicle reference area is
`C_D0 = (A_component / A_ref) * C_D•` (3.75, p.41 / PDF 50). Any port must carry this bookkeeping
explicitly — it is the single most common place to introduce a silent factor error.

## 2. Drag: the OpenRocket component build-up

Written in the derivation style `aerodynamics.tex` uses: what the term is, where it comes from,
what it assumes, what it costs to evaluate.

### 2.0 Structure of the method

The zero-incidence axial coefficient is a sum of six independently-derived contributions, each
computed against its own natural area and then rescaled to `S_ref` (3.97, p.52 / PDF 61):

```
C_X0 (= C_D0 = C_A0)  =  C_fric  +  C_nose  +  C_trans  +  C_base  +  C_fin,press  +  C_parasitic
```

Only `C_fric` is already referenced to `S_ref` by construction (3.85); every other term carries an
explicit `A_T / S_ref` factor. Two structural facts matter for the port:

1. **Every term is a function of Mach.** The output of the method is therefore naturally a curve
   `C_X0(Ma)`, not a scalar. This is what makes it an immediate, usable upgrade over the current
   constant `C_X0` (§7), and it is what makes the existing `TabulatedAero` adapter the natural
   consumer (§9, option C).
2. **`C_fric` also depends on Reynolds number**, which depends on density and viscosity, i.e. on
   altitude. `C_X0` is therefore strictly `C_X0(Ma, Re)`, not `C_X0(Ma)` alone. Every reference
   implementation the user supplied sidesteps this by evaluating `Re` at a single fixed
   mid-flight altitude. This is the one real modelling decision the port has to make — see §10 Q3.

Explicitly **excluded by the method itself** (§3.4, p.41 / PDF 50): fin–body interference drag and
fin-tip vortex drag, "ignored as small compared to the other sources". A port must not add them
back in (the user's MATLAB does — see §6).

The boundary layer is assumed **fully turbulent everywhere** (§3.4.1, p.43 / PDF 52). The thesis
states both the fully-turbulent and partially-laminar variants were implemented and tested, and
the apogee difference was under 5% for all designs tested, so only the turbulent one is kept. The
port should follow this and state the assumption, rather than offer a laminar option.

### 2.1 Skin friction (§3.4.2, p.43–46 / PDF 52–55)

Definition (3.77): `C_f = D_friction / (1/2 rho v_0^2 A_wet)`, i.e. referenced to total wetted
area (body + both sides of every fin).

Base coefficient, by Reynolds regime (3.78, 3.79, 3.80, 3.81):

```
R_crit = 51 * (R_s / L)^(-1.039)                        (3.79)
C_f = 1.48e-2                        if R < 1e4         (3.81, low-Re floor)
C_f = 1 / (1.50*ln(R) - 5.6)^2       if 1e4 < R < R_crit  (3.78, smooth turbulent)
C_f = 0.032 * (R_s / L)^0.2          if R > R_crit        (3.80, roughness-limited)
```

`R_s` is a surface roughness height; the thesis's Table 3.2 (p.44 / PDF 53) gives the menu:
average glass 0.1 um, finished/polished 0.5, optimum paint-spray 5, planed wood 15, **aircraft
mass-production paint 20**, smooth cement 50, dip-galvanized 150, badly sprayed paint 200, raw
wood 500, average concrete 1000 um. (20 um is the value the MATLAB picks — it is a legitimate
table entry, not an invention.)

Compressibility correction (3.82, 3.83, 3.84, p.45 / PDF 54):

```
subsonic,  both regimes:        C_fc = C_f * (1 - 0.1*M^2)              (3.82)
supersonic, smooth turbulent:   C_fc = C_f / (1 + 0.15*M^2)^0.58        (3.83)
supersonic, roughness-limited:  C_fc = C_f / (1 + 0.18*M^2)             (3.84)
```

with the stated rule that **the corrected roughness-limited value is not used if it would fall
below the corresponding turbulent value** (text immediately after 3.84). Note the thesis gives no
blending function across `M ~ 1`; it switches. (The MATLAB blends — §6.)

Conversion to reference area (3.85, p.46 / PDF 55):

```
C_fric = C_fc * [ (1 + 1/(2*f_B)) * A_wet,body  +  (1 + 2*t/c_bar) * A_wet,fins ] / A_ref
```

`f_B` is the vehicle fineness ratio, `t` the fin thickness, `c_bar` the fin mean aerodynamic
chord, and `A_wet,fins` **includes both sides of the fins**. The two bracketed factors are form
corrections: body cylindrical curvature, and fin finite thickness. The fin-thickness factor is the
reason fin thickness does *not* reappear as a separate pressure-drag term (§3.4.4 opening, p.49 /
PDF 58).

### 2.2 Nose cone pressure drag (§3.4.3, p.46–48 / PDF 55–57, + App. B)

**Low subsonic** (3.86, p.47 / PDF 56): `C_D•,M=0 = 0.8 * sin^2(phi)` where `phi` is the joint
angle between the nose cone and the body. A smooth tangential joint gives exactly zero. The
thesis stresses this coefficient *cannot* be Prandtl-corrected (the mechanism is flow separation,
not compressibility) and is valid only at low subsonic speed.

**High subsonic, up to the start of the transonic method** (3.87, p.48 / PDF 57):

```
C_D•,pressure = a * M^b + C_D•,M=0        (3.87)
```

with `a`, `b` fitted so that the value and the derivative match the transonic method at its lower
bound (`M = 0.8`). This is an interpolation function chosen to resemble the Prandtl factor shape,
with zero derivative at `M = 0` and non-decreasing behaviour — not a physical law.

**Transonic and supersonic** is Appendix B. Two routes:

*Blunt cylinder / stagnation reference* (B.1, B.2, p.108–109 / PDF 117–118) — the `f_N -> 0` limit
of every nose shape, and separately the leading-edge and launch-lug reference curve:

```
q_stag/q = 1 + M^2/4 + M^4/40                            if M < 1      (B.1)
q_stag/q = 1.84 - 0.76/M^2 + 0.166/M^4 + 0.035/M^6       if M > 1      (B.1)
C_D•,stag = 0.85 * (q_stag/q)                                          (B.2)
```

*Conical nose* (B.3–B.6, p.109–110 / PDF 118–119):

```
tan(eps) = (d/2)/l = 1/(2*f_N)                                         (B.3)
C_D•,pressure = 2.1*sin^2(eps) + 0.5*sin(eps)/sqrt(M^2-1)   for M >~ 1.3   (B.4)
d(C_D•)/dM |_{M=1} = 4/(gamma+1) * (1 - 0.5*C_D•,M=1)                  (B.5)
C_D•,M=1 = 1.0 * sin(eps)                                              (B.6)
```

Between `M = 1` and `M = 1.3` the coefficient is a **polynomial interpolation** with the boundary
conditions from (B.4)/(B.5)/(B.6); between `M = 0` and `M = 1` it is (3.87).

*All other shapes* (ellipsoidal, power, parabolic, Haack, Von Karman) use experimental data
(B.7, B.9, p.110/112 / PDF 119/121). Fineness-ratio and Mach effects are separable:

```
C_D•,pressure = C_0 * (C_3 / C_0)^(log_4(f_N + 1))                     (B.9)
```

where `C_0` is the blunt-cylinder value (B.2) at that Mach, and `C_3` is the measured pressure drag
of that same nose *shape* at fineness ratio 3, read from Stoney's data curves. **The thesis does
not print the `C_3` curves** — it says they "are written into the software as data curve points".
This is the one input the techdoc cannot supply and the port must source elsewhere (§10 Q1).

*Ogives* (B.8, p.112 / PDF 121): no data exists, so an ogive is taken as the conical result scaled
by a shape factor `0.72*(kappa - 0.5)^2 + 0.82`, which is 1 at `kappa = 0` and `kappa = 1`, and
0.82 at `kappa = 0.5`. **This 0.82 belongs to ogives only** — see §6, the MATLAB misapplies it.

### 2.3 Transition (shoulder / boattail) pressure drag (§3.4.3, p.48–49 / PDF 57–58)

See §4 — this is the user's explicit question and gets its own section.

### 2.4 Fin pressure drag (§3.4.4, p.49–50 / PDF 58–59)

Split into leading edge and trailing edge; fin *thickness* was already handled in `C_fric` (2.1).

Rounded leading edge (3.89) — a circular cylinder in cross flow with no base drag:

```
C_D•,LE_perp = (1 - M^2)^(-0.417) - 1          for M < 0.9
             = 1 - 1.785*(M - 0.9)             for 0.9 < M < 1
             = 1.214 - 0.502/M^2 + 0.1095/M^4  for M > 1       (3.89)
```

Square (rectangular-profile) leading edge (3.90): `C_D•,LE_perp = C_D•,stag` (B.2).

Sweep correction by the cross-flow principle (3.91): `C_D•,LE = C_D•,LE_perp * cos^2(Gamma_L)`,
`Gamma_L` the leading-edge angle (for free-form fins, the average leading-edge angle).

Trailing edge (3.92 + text): square profile `C_D•,TE = C_D•,base`; rounded edges, half of it;
tapering (airfoil) trailing edge, zero.

Total (3.93): `C_D•,pressure = C_D•,LE + C_D•,TE`, **referenced to the fin frontal area
`N * t * s`** (text after 3.93).

### 2.5 Base drag (§3.4.5, p.50–51 / PDF 59–60)

```
C_D•,base = 0.12 + 0.13*M^2    if M < 1
          = 0.25 / M           if M > 1                        (3.94)
```

Referenced to the base area. The motor-exhaust correction is "subtract the area of the thrusting
motors from the base reference area" (p.51 / PDF 60) — so the base reference area is
`A_base - A_motor`, and a base the same size as the motor generates no base drag at all. This is
a **burning/coasting-dependent term**, i.e. the only part of the drag build-up that changes during
a flight for reasons other than Mach/Re. Note for the port: it means `C_X0` is a function of
`(Ma, Re, burning?)`, not of `(Ma, Re)` alone.

The thesis explicitly neglects the effect of a rear body slope on base *pressure* (only the
reduced base area is taken), stating this is small compared with the area effect.

### 2.6 Parasitic drag — launch lugs and rail buttons (§3.4.6, p.51–52 / PDF 60–61)

```
C_D•,parasitic = max{1.3 - 0.3*l/d, 1} * C_D•,stag              (3.95)
A_parasitic   = pi*r_ext^2 - pi*r_int^2 * max{1 - l/d, 0}       (3.96)
```

`l` and `d` are the lug's length and diameter. The reference area interpolates between a wire loop
(`l = 0`, inside of the tube is not frontal area) and a solid cylinder (`l > d`, it is). Rail pins
are modelled as lugs with the same frontal area and length equal to their diameter. The thesis
notes launch guides are typically 0–10% of the total drag.

### 2.7 Angle-of-attack extension (§3.4.7, p.52–53 / PDF 61–62) — D7-relevant

`C_D0 = C_A0` is the zero-incidence value. At incidence the thesis scales `C_A` by **a two-part
polynomial in `alpha`** defined only by its boundary data: value 1 at `alpha = 0`, 1.3 at
`alpha = 17 deg`, 0 at `alpha = 90 deg`, with zero derivative at all three points.

**The thesis does not print this polynomial's coefficients** — it is described in words only
(p.53 / PDF 62). Any port of the AoA extension must either reconstruct it from those six
constraints (two cubics, `C^1` at the join, is the obvious reading) or take it from the OpenRocket
source. This is an open question (§10 Q2), but a **D7-gated** one: at M1, `alpha == 0` identically
and the scaling factor is exactly 1, so nothing is lost by deferring it.

## 3. Normal force / lift: extended Barrowman

**The headline fact for this whole proposal:** the techdoc's lift method *is* Barrowman's method.
The thesis says so in its own words (§1.1, p.3 / PDF 12): "The methods presented will largely
follow the methods developed by Barrowman ... Several extensions to the methods will be added".
§3.2 (p.21 / PDF 30) restates Barrowman's six assumptions unchanged (near-zero AoA, steady
non-rotational flow, rigid body, sharp nose tip, flat-plate fins, axisymmetric body).

So "replace Barrowman with OpenRocket" is **not** a meaningful framing on the lift side. What the
techdoc actually offers over the classical method is a specific, enumerable list of six extensions.
That list, not a replacement, is the deliverable.

### 3.1 Body components (§3.2.1, p.21–24 / PDF 30–33)

Slender-body normal force (3.15)–(3.19):

```
C_N    = (2 sin(alpha) / A_ref) * [A(l) - A(0)]                    (3.18)
C_Na   = (2 / A_ref) * [A(l) - A(0)] * (sin(alpha)/alpha)          (3.19)
```

**Extension 1 — the `sin(alpha)/alpha` factor.** Barrowman linearises `sin alpha ~ alpha`; the
thesis deliberately does not (p.22 / PDF 31: "contrary to the original derivation, we shall not
make this simplification"). It tends to 1 as `alpha -> 0`, so the two agree exactly in the
small-angle limit and diverge at large incidence. **Zero effect at M1** (`alpha == 0`).

Pitching moment and per-component CP (3.24, 3.25, 3.28):

```
C_m  = (2 sin(alpha) / (A_ref d)) * [l*A(l) - V]                   (3.24)
X_B  = (l*A(l) - V) / (A(l) - A(0))                                (3.28)
```

`V` is the component's enclosed volume. Note (3.28) is **exact for any smooth axisymmetric shape**
— it needs only `A(l)`, `A(0)` and `V`. This is strictly more general than the current code's
hard-wired `2/3 * L_nose` cone constant (§7), and it is cheap: one volume integral per component,
computed once at build time.

A cylindrical body tube contributes exactly 0 to `C_Na` (3.19 with `A(l) = A(0)`) — stated
explicitly on p.23 / PDF 32.

**Extension 2 — Galejs body lift** (3.26, 3.27, p.24 / PDF 33). The correction the thesis adds
for the lift of long slender bodies, significant at a few degrees of incidence:

```
C_N,lift  = K * (A_plan / A_ref) * sin^2(alpha),      K ~ 1.1      (3.26)
X_lift    = integral(x * 2 r(x) dx) / A_plan                       (3.27)
```

i.e. the body-lift force acts at the **centroid of the planform area**, which is a different
station from (3.28). The thesis keeps `sin^2 alpha` rather than Galejs's own `alpha^2`
simplification. **Zero effect at M1**, and `O(alpha^2)` so it also vanishes from any linearised
slope — this is a genuinely M2+ term.

Component sum (3.29, p.25 / PDF 34) — identical in form to what `aerodynamics.tex` lines 151–156
already states:

```
X = sum_i X_i (C_Na)_i / sum_i (C_Na)_i                            (3.29)
```

### 3.2 Fins (§3.2.2, p.25–34 / PDF 34–43)

CP of a fin, subsonic (3.30)–(3.34). The thesis uses the mean-aerodynamic-chord integral form
rather than Barrowman's closed form, because it extends to elliptical and free-form fins; for a
trapezoidal fin it reproduces Barrowman exactly:

```
X_f = (X_t/3)*(C_r + 2 C_t)/(C_r + C_t) + (1/6)*(C_r^2 + C_t^2 + C_r C_t)/(C_r + C_t)   (3.34)
```

**Extension 3 — the fin CP moves aft above Mach ~0.5** (3.35, 3.36, p.27 / PDF 36). Barrowman
freezes it at 25% MAC; the thesis holds 25% up to `M = 0.5`, uses the empirical supersonic form
`X_f/c_bar = (AR*beta - 0.67)/(2*AR*beta - 1)` for `M > 2`, and interpolates with a fifth-order
polynomial between, constrained by `p(0.5)=0.25, p'(0.5)=0, p(2)=f(2), p'(2)=f'(2), p''(2)=0,
p'''(2)=0`. This is a **CP/static-margin effect**, not a force-magnitude effect.

Single-fin `C_Na`, subsonic (3.37)–(3.40, p.28–29 / PDF 37–38), from Diederich's semi-empirical
method with `C_Na0 = 2*pi/beta` (thin-airfoil theory, Prandtl-corrected):

```
                        2*pi * (s^2 / A_ref)
(C_Na)_1  =  ----------------------------------------------            (3.40)
             1 + sqrt( 1 + ( beta*s^2 / (A_fin * cos(Gamma_c)) )^2 )
```

**Extension 4 — the `beta = sqrt(1 - M^2)` factor** inside the radical. Classical Barrowman is the
`beta = 1` (incompressible) case. This is a real, continuous Mach dependence of the fin lift slope,
and therefore of the whole vehicle CP and static margin — it is the single most consequential lift
extension, and the one the user's MATLAB lift files do **not** have (§6).

**Extension 5 — multi-fin summation for any `N`, any roll angle** (3.50)–(3.54, p.32–34 / PDF
41–43). Each fin sees local incidence `alpha_i = alpha sin(Lambda_i)`, contributes
`(C_Na)_1 sin^2(Lambda_i)`, and for `N >= 3` equally spaced fins the sum collapses to the constant
`N/2` (3.53) — independent of roll angle. Plus a fin–fin interference factor for crowded sets
(3.54): 1.000 for `N_tot <= 4`, 0.948 (5), 0.913 (6), 0.854 (7), 0.810 (8), 0.750 (>8).

A footnote on p.33 / PDF 42 is worth recording: OpenRocket **removed** an earlier 15%/6% roll-angle
reduction for 3-/4-fin sets in version 0.9.6, because it produced CP locations noticeably different
from the pure Barrowman method. The thesis's own position is "follow tested and tried Barrowman".

**Extension 6 — supersonic fin `C_Na`** (3.41)–(3.49, p.30–31 / PDF 39–40), a third-order Busemann
expansion with `K_1 = 2/beta`, `K_2`, `K_3` polynomial in `M` and `gamma`, giving
`(C_Na)_1 = (A_fin/A_ref)(K_1 + K_2 alpha + K_3 alpha^2)`. Note this one is *explicitly*
AoA-dependent beyond first order.

Fin–body interference (3.55, 3.56, p.34 / PDF 43):

```
K_T(B) = 1 + r_t / (s + r_t)                                       (3.56)
```

`r_t` the body radius at the fin root, `s` the fin span root-to-tip. Only the body-on-fin effect is
kept; fin-on-body is stated to be significantly smaller and is ignored. **This is already in the
project's code, verbatim** (§7).

### 3.3 Pitch damping (§3.2.3, p.35 / PDF 44)

`C_damp = 0.55 * (l^4 r_t)/(A_ref d) * (omega^2/v_0^2)` (3.59) for body parts, computed separately
fore and aft of the CG with an average body radius, plus a fin term. This maps onto
`aerodynamics.tex` §model:aerodynamics:damping and is correctly D7-gated there already — out of
scope for this proposal, listed only so the family inventory is complete.

## 4. Diameter transitions: shoulders vs boattails

This is the user's explicit question (d), and the techdoc's answer is **asymmetric**: an increasing
diameter and a decreasing diameter are treated by two *different* drag formulas, while lift treats
them with one formula that just changes sign.

### 4.1 Lift / normal force — one formula, signed

(3.19) depends only on `A(l) - A(0)`. For a transition of fore diameter `d_f` and aft diameter
`d_b`, with `A_ref = pi d_ref^2 / 4`:

```
C_Na,transition = 2 * [ (d_b/d_ref)^2 - (d_f/d_ref)^2 ] * (sin alpha / alpha)
```

- **increasing diameter (shoulder/flare)**: `d_b > d_f` -> **positive** `C_Na`, stabilising if aft
  of the CG, destabilising if forward of it;
- **decreasing diameter (boattail)**: `d_b < d_f` -> **negative** `C_Na`. A boattail genuinely
  subtracts from the vehicle normal-force slope, and (because `X` in 3.29 is a slope-weighted mean)
  a negative contribution at an aft station pulls the vehicle CP *forward*.

This is exactly what all three LIFT MATLAB files compute, and it is the only transition term the
project's current `barrowman.py` is missing (§7).

### 4.2 Drag — two different formulas

**Shoulder (increasing diameter), p.48 / PDF 57.** The thesis states plainly: *"In the case of
shoulders, the pressure drag coefficient is assumed to be the same as that of a nose cone, except
that the reference area is the difference between the aft and fore ends of the transition."* So:
run the **whole nose-cone pressure drag machinery of §2.2** (3.86 / 3.87 / App. B, selected by the
transition's own shape and its own fineness ratio) and reference it to
`A = pi/4 * (d_b^2 - d_f^2)`. The non-smooth joint at the start of a shoulder is explicitly
ignored, since it raises pressure and so cannot cause separation.

The thesis flags this as its own weak point: *"while this assumption is reasonable at subsonic
velocities, it is somewhat dubious at supersonic velocities ... no comprehensive data set of
shoulder pressure drag at supersonic velocities was found"*, and OpenRocket raises a user-visible
warning when a supersonic simulation contains a shoulder. **A port should carry that warning
forward as an explicit validity flag, not silently extrapolate.**

**Boattail (decreasing diameter), p.49 / PDF 58, Eq. (3.88):**

```
                      A_base                  { 1          if gamma < 1
C_D•,pressure  =  ------------- * C_D•,base *  { (3-gamma)/2 if 1 < gamma < 3
                   A_boattail                 { 0          if gamma > 3
with  gamma = l / (d_1 - d_2)                                       (3.88)
```

`gamma` is the length-to-height ratio of the boattail; `gamma = 1` and `gamma = 3` correspond to
reduction angles of 27 deg and 9 deg. The physics is a limit argument: a zero-length boattail is
just a base, so its pressure drag equals the full base drag; a gentle enough slope lets the
pressure recover gradually and the pressure drag vanishes. `C_D•,base` is (3.94). The same equation
is used supersonically with a warning, even though expansion fans, not shocks, govern there.

**Ambiguity to resolve (§10 Q4):** the thesis writes `A_base / A_boattail` without defining
`A_base` for a boattail. Two readings are possible — the annular area actually lost across the
transition, `pi/4 (d_1^2 - d_2^2)`, or the aft area `pi/4 d_2^2`. The MATLAB uses the annulus.
The annulus reading is the one that makes the zero-length limit consistent with 2.5 (a zero-length
boattail from `d_1` to `d_2` is exactly the annular base step), so it is almost certainly right,
but it should be confirmed against OpenRocket's source rather than assumed.

**Consequence for the project:** a transition is not one component with one drag term. Increasing
diameter needs the nose-cone shape machinery; decreasing diameter needs the base-drag machinery.
Any `geometry` schema has to carry enough to tell them apart (fore diameter, aft diameter, length,
and — for shoulders — the transition's *shape*, because §2.2's route depends on it).

### 4.3 Base drag interaction

The vehicle base area in (3.94)/§2.5 is the **aft-most** diameter, i.e. the boattail's exit
diameter, not the main tube. A boattail therefore buys drag twice: it reduces `A_base` in §2.5, and
it adds its own (3.88) term. Both must be present or the boattail will look free.

## 5. MATLAB -> techdoc equation mapping

### 5.0 What is actually in the six files

| File | Geometry it models | Blocks |
|---|---|---|
| `DRAG/cd_mach_03_same.m` | one constant 8 cm tube, no transitions at all | original 0.1–0.7, OR 0.1–1.3, OR-supersonic 1.3–3.0 |
| `DRAG/cd_mach_03_increase_D.m` | 8 cm -> 5.9 cm transition + 5.72 -> 4.83 cm tail cone — i.e. **decreasing** | same three blocks |
| `DRAG/cd_mach_03_decrease_D.m` | 8 cm -> 10.3 cm flare — i.e. **increasing**; tail cone zeroed | same three blocks, plus a hand-written flare branch |
| `LIFT/cles_calc_lift_sameD.m` | no mid-body transition, but a 5.72 -> 4.83 cm tail cone; `d_ref = 8 cm` | classical Barrowman only |
| `LIFT/calc_lift_decreaseD.m` | 8 -> 5.9 cm + 5.9 -> 4.83 cm tail; `d_ref = 8 cm` | classical Barrowman only |
| `LIFT/cles_calc_lift_increaseD.m` | 8 -> 10.3 cm + 10.3 -> 7.54 cm tail; `d_ref = 10.3 cm` | classical Barrowman only |

**Two naming problems worth raising with the user before anything is ported:**

1. The two DRAG filenames are **swapped relative to their contents**. `..._increase_D.m` models a
   diameter decrease (its own figure title says "Decreasing Diameter (8 cm to 5.9 cm)");
   `..._decrease_D.m` models a flare (its title says "8cm to 10.3cm Flared Shoulder"). Anyone
   porting by filename will get the two cases backwards.
2. `LIFT/cles_calc_lift_sameD.m` is not a constant-diameter vehicle — it still has a boattail
   (`dbb = 4.83`, `dff = 5.72`) and so a non-zero, negative transition term. "Same D" apparently
   means "no mid-body transition", not "no transition".

### 5.1 Drag, the `%% ADDED BY CLAUDE: OpenRocket method` block — traces cleanly

Every line below was checked against the techdoc text, not assumed.

| MATLAB | techdoc | Verdict |
|---|---|---|
| `Cf_turb = 1./(1.5*log(Reo)-5.6).^2` | (3.78) p.43/PDF 52 | exact |
| `Cf_turb(Reo<1e4) = 1.48e-2` | (3.81) p.44/PDF 53 | exact |
| `Re_crit = 51*(Rs/Lt)^(-1.039)` | (3.79) p.44/PDF 53 | exact |
| `Cf_rough = 0.032*(Rs/Lt)^0.2` | (3.80) p.44/PDF 53 | exact |
| `Rs = 20e-6` | Table 3.2 p.44/PDF 53 ("paint in aircraft mass production") | legitimate table value |
| `1-0.1*m.^2` | (3.82) p.45/PDF 54 | exact |
| `1./(1+0.15*m.^2).^0.58` | (3.83) p.45/PDF 54 | exact |
| `1./(1+0.18*m.^2)` | (3.84) p.45/PDF 54 | exact |
| `Cfc(rough) = max(rough, turb)` | text after (3.84) | exact (the "should not be used if smaller" rule) |
| `CD_fric = Cfc.*((1+1/(2*FR))*SW + (1+2*tf/c)*(2*SF))/SBT` | (3.85) p.46/PDF 55 | exact, incl. `2*SF` for both fin sides |
| `ormach_qr` two-branch | (B.1) p.108/PDF 117 | exact |
| `CD_stag = 0.85*ormach_qr(Mo)` | (B.2) p.109/PDF 118 | exact |
| `CD_base = 0.12+0.13*M^2 / 0.25/M` | (3.94) p.50/PDF 59 | exact |
| `CD_b = CD_base*((pi/4)*D3^2 - A_motor)/SBT` | (3.94) + text p.51/PDF 60 | exact (motor-area subtraction) |
| `expo = log(fN+1)/log(4)` | `log_4(f_N+1)` in (B.9) p.112/PDF 121 | exact |
| `nose_f = C0.*(C3./C0).^expo` | (B.9) | exact in form |
| power-law `a_lo*M^b_lo` below `M=0.8` | (3.87) p.48/PDF 57 with `(C_D,M=0)_p = 0` | exact in form (smooth joint -> zero constant term) |
| `CD_LEr` three-branch | (3.89) p.49/PDF 58 | exact |
| `case 'square': CD_LE = CD_stag` | (3.90) p.50/PDF 59 | exact |
| `cos(Gam_L)^2` | (3.91) p.50/PDF 59 | exact |
| `CD_TE` = base / 0.5*base / 0 | (3.92) + text p.50/PDF 59 | exact for the three profiles |
| `*(N*tf*SS)/SBT` | text after (3.93) p.50/PDF 59 | exact (fin frontal area `N t s`) |
| boattail `gam = bt_len/(bt_fore-bt_aft)`, `fg` = 1 / (3-gam)/2 / 0 | (3.88) p.49/PDF 58 | exact |
| `ormach_cone` cubic between M=1 and 1.3 from `C1,s1,Ch,sh` | (B.4),(B.5),(B.6) + text p.110/PDF 119 | exact in form |
| `CD0_or = CD_fric + CD_nose + CD_bt + CD_b + CD_finP + CD_LL_or` | (3.97) p.52/PDF 61 | exact structure |

### 5.2 Lift, all three LIFT files — classical Barrowman, i.e. the `beta = 1` special case

| MATLAB | techdoc | Verdict |
|---|---|---|
| `CN_N = 2*(d_nose_base/dr)^2` | (3.19) p.22/PDF 31 with `A(0)=0`, `sin a/a -> 1` | exact special case |
| `CN_T = 2*((db/dr)^2-(df/dr)^2)` | (3.19), transition | exact special case |
| `CN_TT` (tail cone) | (3.19), boattail; negative by construction | exact special case |
| `K_FB = 1 + d/(2s+d)` | (3.56) p.34/PDF 43, `1 + r_t/(s+r_t)` | algebraically identical |
| `L_F = sqrt(s^2 + (X_F + (C_T-C_R)/2)^2)` | midchord line length, `s/cos(Gamma_c)` | identical |
| `N*4*(s/dr)^2 / (1+sqrt(1+(2 L_F/(C_R+C_T))^2))` | (3.40) p.29/PDF 38 x (3.53) `N/2` | **identical only at `beta = 1`** |
| `CN_alpha_total = CN_N + CN_T + CN_TT + CN_alpha_F_rad` | (3.29) numerator p.25/PDF 34 | correct sum, but see below |

Worth spelling out, because it is the whole argument of §9: Niskanen's per-fin (3.40) at
`beta = 1`, `A_ref = pi d^2/4`, `A_fin = (C_r+C_t)s/2` reduces to
`8(s/d)^2 / (1 + sqrt(1 + (2 l_m/(C_r+C_t))^2))`, and multiplying by the `N/2` of (3.53) gives
exactly the MATLAB's `4N(s/d)^2 / (...)`. The two are the same equation. **The LIFT files contain
no OpenRocket extension at all** — no `beta`, no `sin(alpha)/alpha`, no Galejs body lift, no CP
stations, no multi-fin interference factor, no supersonic treatment.

They also compute **no `x_cp` whatsoever** — only a `C_Na` total. They therefore cannot produce a
centre of pressure or a static margin, which is the one lift output that is arguably useful at M1
(§8).

## 6. MATLAB findings that do NOT trace to the techdoc

Raised, not resolved. Grouped by severity.

### 6.1 Blocking — a whole half of each DRAG file is a different method

The **original block (Mach 0.1–0.7)** of every DRAG file is not the OpenRocket method and does not
correspond to any techdoc equation. Its own comments cite "paper Eq. 15", "Eq. 24", "Eq. 28",
"Fig. 44" — equation numbers that exist in none of the techdoc sections read. It is a classical
Hoerner/Mandell-lineage correlation set (the specific combination `0.455/log10(R)^2.58`,
`1.02*Cf*(1+1.5/FR^1.5)`, `0.029/sqrt(C_D)`, `(d3/d1)^3` is the signature of the
amateur-high-power-rocketry drag literature, not of Niskanen).

Term by term:

| Original-block term | techdoc equivalent | Status |
|---|---|---|
| `Cf = 0.455./(log10(Re).^2.58 .* (1+0.144*M.^2).^0.65)` | (3.78) is `1/(1.50 ln R - 5.6)^2`; compressibility is (3.82) `*(1-0.1M^2)` | **different formula and different correction** |
| `CD_NBT = 1.02*Cf*(1+1.5/FR^1.5)*(SW/SBT)` | (3.85) uses `(1 + 1/(2 f_B))` and no 1.02 | **different form factor** |
| `CDB_S = 0.029/sqrt(CD_NBT)` | (3.94) `0.12+0.13M^2` | **different base-drag law entirely** |
| `CDB = CDB_S*(D3/D1)^3` ("boat-tail law, Eq. 28") | (3.88) `gamma`-piecewise x area ratio | **different boattail law** |
| `CDINT = CDOFA*(CR*D2/(2*SBT))*N` (fin–body interference) | §3.4, p.41/PDF 50 explicitly **ignores** interference drag | **term the method deliberately excludes** |
| `CDLL = (1.2*S_LL + 0.0045*S_LLw)/SBT` | (3.95)/(3.96) | **different constants and different reference area** |
| separate fin Reynolds `ReF` from mean chord | §3.4.2 uses one rocket-wide `C_f` | **structural difference** |

Consequence: the two blocks are **not two Mach ranges of one model** — they are two different
models stitched at `M = 0.7`. The scripts themselves print the size of the step at the join
(`fprintf('...step of %.4f at the join...')`), which is an acknowledgement that the curve is
discontinuous there. **The port should take the OpenRocket block only, across the whole Mach
range, and discard the original block.** If the user wants the original block preserved, that is a
second, separate coefficient source, not part of this one.

### 6.2 Blocking — the angle-of-attack drag block has no techdoc basis at all

```matlab
CLa  = 2*pi*AR./(2+sqrt(4+AR^2*(1-M.^2+tanLc2^2)));
CDiF = CL.^2/(pi*AR*ew)*(SF/SBT);          % ew = 0.75, "paper Fig. 44"
dCDB = CNa_body*(aoa*pi/180).^2 + Cdc*(Ap/SBT)*sind(aoa).^3;   % Cdc = 0.9
k_roll = 0.5;
CD_roll = CD0 + dCDB + k_roll*CDiF;
```

- `CLa` is a DATCOM/Diederich-Polhamus lifting-surface arrangement, close in spirit to (3.40) but
  not the same expression (it carries `1 - M^2 + tan^2(Gamma_c/2)` inside the radical and a
  leading `2*pi*AR/(2+...)`, where (3.40) has `2*pi*s^2/A_ref / (1 + sqrt(1 + (...)^2))`).
- `CDiF`, induced drag from fin lift with a span-efficiency `e_w = 0.75` read off a figure in an
  unnamed paper: **the techdoc has no induced-drag term anywhere.** Its entire AoA treatment is
  the unprinted two-part scaling polynomial of §3.4.7 (§2.7 above).
- `Cdc = 0.9`, `K_b sin^3(alpha)` is an Allen–Perkins cross-flow drag term. The techdoc's nearest
  relative is Galejs body lift (3.26), which is a **normal force**, uses `K ~ 1.1`, and goes as
  `sin^2(alpha)`, not a drag going as `sin^3`.
- `CNa_body = 2*(D3/D1)^2` is literally (3.19) — a **normal-force slope** — and the MATLAB adds it
  into a **drag** expression as an `alpha^2` coefficient (`K_b_pot`). The comment in
  `cd_mach_03_increase_D.m` line 125 (`% this might be wrong dCDB= ...`) shows the author was
  already unsure. Flagged as physically unjustified as written.
- `k_roll = 0.5` is described as "3 fins at 120 deg: only about half the fin lift is in the pitch
  plane". The number is (3.53)'s `N/2 / N = 1/2`, but (3.53) belongs to the **normal force**
  summation (3.52)–(3.54) — and is already folded into the `4N(s/d)^2` form used elsewhere in the
  same files. Applying it a second time, to induced drag, is an invention.

All of this is D7-gated anyway (§8), so the practical recommendation is simply **do not port the
AoA drag block**; port §3.4.7 from the techdoc when M2 arrives.

### 6.3 Significant — unverifiable data tables

```matlab
stoneyM  = [0.80 0.90 0.95 1.00 1.05 1.10 1.20 1.30 1.50];
stoneyCD = [0.00 0.02 0.05 0.12 0.17 0.20 0.21 0.20 0.18];
stoneyM_sup   = [1.30 1.50 2.00 2.50 3.00];
stoneyCD3_sup = [0.20 0.18 0.15 0.13 0.12];   % "NASA TR-R-100", Von Karman fN=3
```

These are the `C_3` input to (B.9). The techdoc **does not print them** (p.110 / PDF 119: "these
curves are written into the software as data curve points"). They cannot be verified from this
source. They must be re-derived from OpenRocket's own data files or from Stoney's report before
anything that uses them is called "the OpenRocket method". The supersonic extension to `M = 3` is
a further extrapolation on top, attributed to a document not cited by the thesis at all.

### 6.4 Significant — the 0.82 factor applied to the wrong nose shape

The MATLAB's conical fallback is `CD_nose = 0.82*ormach_cone(Mo, sin(atan(1/(2*fN))))`. The 0.82
is (B.8)'s ogive shape factor at `kappa = 0.5` (p.112 / PDF 121), which applies **to ogives only**.
The modelled nose is a Haack-series body (`y(x) = (R/sqrt(pi)) sqrt(theta - sin(2theta)/2 + C
sin^3(theta))` with `C = 0`, i.e. the LD-Haack / Von Karman shape), for which the techdoc
prescribes the (B.9) data route, and for a genuinely conical nose the techdoc uses (B.4)–(B.6)
**without** any 0.82. Either way the factor does not belong where it is applied.

### 6.5 Moderate — invented smoothing and dropped factors

- `ormach_blend(M, subFun, supFun)` linearly blends the subsonic (3.82) and supersonic
  (3.83)/(3.84) skin-friction corrections across `0.9 <= M <= 1.1`. **The techdoc has no such
  blend** — it switches at `M = 1`. The blend is numerically sensible (it removes a kink) but it
  is the author's addition and changes `C_fric` in the transonic band. Decide deliberately.
- Launch lug: `CD_LL_or = CD_stag*S_LL/SBT` drops the `max{1.3 - 0.3 l/d, 1}` multiplier of
  (3.95) and substitutes a hand-computed `S_LL = nB*dB*hB` for (3.96). Small (0–10% of total per
  the thesis) but easy to do correctly.
- `A_motor = 0` hard-codes coasting. Per §2.5 this is a real burning/coasting switch.

### 6.6 Moderate — the flare branch is hand-built, and half right

In `cd_mach_03_decrease_D.m` (the *increasing*-diameter file):

```matlab
f_flare   = bt_len / (bt_aft - bt_fore);
eps_flare = atan(1/(2*f_flare));
flare_wave    = 0.82*ormach_cone(Mo, sin(eps_flare));
A_flare_ratio = (bt_aft^2 - bt_fore^2) / D1^2;
```

The **structure is right** and matches §4.2: treat a shoulder as a nose cone, reference it to the
area difference. The **details are not**: the 0.82 again (§6.4), and the area ratio
`(d_b^2 - d_f^2)/D1^2` omits the `pi/4` on both numerator and denominator so it happens to cancel
— correct by accident, worth noting so a port does not "fix" it into being wrong. Also the
supersonic-flare variant silently uses the pure (B.4) supersonic form, skipping the M=1..1.3
interpolation the subsonic branch does include.

### 6.7 Moderate — fixed-altitude flow properties

All six files compute `rho`, `mu`, `a_air` once, at `h_alt = 2601/2` m, and therefore produce a
`C_D0` curve valid at exactly one altitude. In a trajectory simulation `Re` varies by an order of
magnitude over the flight. This is the approximation the port must decide about explicitly
(§10 Q3) — it is not a property of the OpenRocket method, it is a property of these scripts.

### 6.8 Moderate — reference-area inconsistency between the drag and lift halves

Every DRAG file references everything to `SBT = pi/4 * D1^2` with `D1 = 8 cm`, including the
flare case where the maximum diameter is 10.3 cm. `LIFT/cles_calc_lift_increaseD.m` instead sets
`dr = 10.3 cm` for the same vehicle. **Coefficients from the drag scripts and the lift scripts for
the flared vehicle are referenced to different areas and cannot be combined without rescaling by
`(10.3/8)^2 = 1.66`.** The project's `aerodynamics.tex` lines 92–98 is explicit that `S_ref` and
`d_ref` are fixed once for the vehicle and are inputs to every coefficient source — so the port
must pick one and rescale, and the choice should be recorded (the techdoc's own `f_B` definition,
p.20 / PDF 29, uses the *maximum* body diameter as the caliber).

### 6.9 Minor — provenance of the "OpenRocket" blocks themselves

The blocks that do follow the techdoc are headed `%% ADDED BY CLAUDE: OpenRocket method` in the
user's own files, i.e. they are LLM-generated, not user-derived. They check out well against the
techdoc (§5.1), but that is a reason to verify rather than to trust, and it is why every row of
§5.1 was checked individually rather than spot-checked.

## 7. Current code reality (verified, not trusted from markers)

The brief warned that `aerodynamics.tex`'s `\notsim` markers at lines 4, 117, 144, 167 are stale.
Checked directly against the worktree:

| Claim | Reality |
|---|---|
| `aerodynamics.tex:4` "nothing in this section is coded" | **stale** — `simulations/flight.py::_aero_drag_from_models` resolves the `aerodynamics` family from the registry on every run and feeds `dynamics/forces.py::drag_force` |
| `:117` linearized "derived here, not coded" | **stale** — `models/aerodynamics/linearized.py::LinearizedAero`, registered as `aerodynamics.linearized`, is the adapter every default run exercises |
| `:144` Barrowman "derived here in full, not coded" | **stale** — `models/aerodynamics/barrowman.py::barrowman_coefficients` exists as a pure helper |
| `:167` tabulated "neither coded nor derived" | **half stale** — `models/aerodynamics/tabulated.py::TabulatedAero` exists and is registered; only the data is missing |

What `barrowman.py` actually implements today (99 lines), and how it lines up with §3:

| Piece | Present? | techdoc equivalent |
|---|---|---|
| nose `C_Na = 2.0` | yes, as `_NOSE_SLOPE = 2.0` | (3.19) with `A(0)=0`, `A(l)=A_ref` |
| nose CP `= (2/3) L_n` | yes, as `_NOSE_X_CP_FRACTION`, **cone only** | (3.28) would give the exact value for any shape |
| fin `C_Na` with `K_fb` | yes, `k_fb = 1 + r_t/(s+r_t)`, `4N(s/d)^2/(1+sqrt(1+(2 l_m/(c_r+c_t))^2))` | (3.40)x(3.53)x(3.56) at `beta = 1` — **identical to the LIFT MATLAB files** |
| fin CP station | **supplied by the caller** as `fin_station`, not computed | (3.34) computes it from geometry |
| transitions | **absent** (its own docstring calls them "future work") | (3.19) — the one thing the LIFT files add |
| `beta` Mach dependence | absent | (3.38)/(3.40) |
| body lift, `sin a/a`, multi-fin factor, supersonic | absent | (3.26), (3.19), (3.54), (3.41)–(3.49) |

So, bluntly: **the project already computes exactly what the user's LIFT MATLAB files compute,
minus the transition terms.** Porting the LIFT files as they stand would add transitions and
nothing else. The real lift upgrade available from the techdoc is the six extensions of §3, none
of which are in the user's MATLAB.

Other facts the port has to work with:

- `FlowState` (`models/protocols.py`) carries **only** `mach` and `angle_of_attack`. The OpenRocket
  drag build-up needs **Reynolds number** as well — i.e. density, velocity, a length and the
  dynamic viscosity. Nothing in the current seam supplies it.
- Viscosity is the open `(c)/reserved` item in `atmosphere.tex` §model:atmosphere:viscosity
  ("a reserved name and formula with no consumer anywhere else in this document"). **This port is
  the consumer.** Sutherland's law becomes required, not reserved.
- `Rocket.geometry` is `dict[str, float]` with **no schema**, and `ModelSelection.params` is
  `dict[str, float|int|str|bool]`. Neither can express an *ordered list of heterogeneous
  components* (nose + tubes + transitions + fin sets + lugs), which is precisely what the component
  build-up consumes. **A geometry schema decision is unavoidable** — it is the largest single piece
  of work in any of the three options (§9) and it is common to all of them.
- `TabulatedAero` today is a Mach-only `np.interp` scaffold that ignores `alpha_z`, registered as
  `aerodynamics.tabulated`, and blocked on data. A Mach-swept `C_X0` curve is exactly the data it
  is blocked on.
- `flight.py` evaluates the atmosphere at a fixed `reference_altitude`, not the live altitude
  (documented in its own docstring). So a fixed-`Re` drag table loses **nothing** relative to
  today's wiring; it would start losing something the day an altitude-varying atmosphere tier is
  registered.

## 8. D7 scope: drag half vs lift half

**Recommendation: build the drag half now; build the lift half's *coefficient computation* now but
wire it only to diagnostics, never to forces; defer every AoA-dependent term to M2.**

### 8.1 The drag half is unambiguously in scope at M1

The axial coefficient at zero incidence is the only aerodynamic number the point-mass RHS consumes
(`net_axial_force(thrust, drag)` in `dynamics/rhs_point.py`). The OpenRocket build-up produces
exactly that number, as a function of Mach, with no reference to attitude or incidence anywhere in
§2.1–§2.6. Nothing in it is D7-gated.

The accuracy argument is concrete: today `LinearizedAero` returns a **constant** `C_X0`. Every
Mach dependence in §2 — the transonic nose wave-drag rise through `M = 1`, base drag going from
`0.12 + 0.13 M^2` to `0.25/M`, the leading-edge `(1-M^2)^(-0.417)` approach to `M = 0.9`, the
`(1 - 0.1 M^2)` friction correction — is currently absent. For a vehicle that goes transonic this
is not a refinement, it is the difference between a drag curve and a flat line. This is the real
content of the user's "OpenRocket's is more accurate".

### 8.2 The lift half splits into three pieces, not two

**(a) `C_Na` and `x_cp` as numbers — already computed today, already unused in forces, worth
upgrading now.** `barrowman.py` already produces both, and `flight.py` already carries them into
`LinearizedAeroConfig` without any force consuming the resulting `C_Z`. Replacing a cone-only
`(2/3) L_n` and a caller-supplied `fin_station` with the exact (3.28)/(3.34) stations, and adding
the transition terms of (3.19), is a strict improvement to numbers the project **already carries**.
It changes no force, crosses no D7 boundary, and costs little once the geometry schema exists
(which the drag half needs anyway).

**(b) Static margin as a diagnostic — valuable at M1, but blocked on something that is not D7.**
`aerodynamics.tex` lines 64–71 already defines `SM = (x_cp - x_cm(t))/d_ref` and points at
§sec:analysis:metrics:static-margin. A better `x_cp` directly improves it. **The blocker is that
`x_cm(t)` is not coded at all** — the model-coverage audit's §9 item 8: the centre-of-mass
subsubsection of `mass.tex` is the single uncoded item in the whole audit carrying no `\notsim`
marker. So static margin is reachable at M1, and the missing piece belongs to the mass family, not
to the dynamics model. Worth putting to the user, because it makes a genuinely useful M1
deliverable ("is my rocket stable, and does it stay stable as it burns?") available for one small
extra ticket rather than waiting for M2.

**(c) Normal force actually entering the equations of motion — correctly D7-gated.** `C_N` only
produces a force through `alpha`, and M1 hardcodes `angle_of_attack = 0.0`. Every term in §3 that
carries an `alpha` (Galejs body lift, `sin a/a`, supersonic `K_2 alpha + K_3 alpha^2`, and the
whole AoA drag extension of §2.7) multiplies by exactly zero at M1. Building them now would mean
writing, testing and maintaining code that provably cannot change a single simulation output —
and, worse, that cannot be *validated* by any M1 test, because there is no AoA to vary. Defer.

### 8.3 Proposed scope line

| Piece | Now (M1) | Deferred |
|---|---|---|
| `C_X0(Ma)` full build-up, §2.1–2.6 | **yes** | — |
| Reynolds/viscosity plumbing (Sutherland) | **yes** (prerequisite) | — |
| Shoulder & boattail drag, §4.2 | **yes** | — |
| Component geometry schema | **yes** (prerequisite, shared) | — |
| `C_Na` per component incl. transitions, (3.19) | **yes**, as numbers | — |
| Exact per-component CP, (3.28)/(3.34) | **yes**, as numbers | — |
| `beta` Mach dependence of fin `C_Na`, (3.40) | **yes** (a Mach dependence, not an AoA one) | — |
| Static-margin diagnostic | yes **if** `x_cm(t)` is scoped with it | else defer |
| Galejs body lift (3.26)/(3.27) | no | M2 |
| `sin(alpha)/alpha` (3.19) | no | M2 |
| AoA axial-drag scaling §3.4.7 | no | M2 |
| Supersonic fin `C_Na` (3.41)–(3.49) | no | M2/M3 |
| Pitch damping (3.57)–(3.59) | no | M2 (already gated in `aerodynamics.tex`) |

## 9. Integration options A / B / C

All three share the same unavoidable prerequisites, so these are **not** part of the comparison —
they are the fixed cost of doing this at all:

- **P1. A component-geometry schema.** `Rocket.geometry: dict[str, float]` cannot express an
  ordered list of heterogeneous components (nose, tubes, transitions, fin sets, lugs). Required by
  every option. Largest single chunk of work.
- **P2. Reynolds number reaching the coefficient source**, which requires dynamic viscosity
  (Sutherland's law — currently a reserved formula in `atmosphere.tex` with no consumer).
- **P3. Nose-cone `C_3` data curves** (§6.3) — the one input the techdoc does not print.

### Option A — replace the Barrowman helper with an OpenRocket one

Delete `models/aerodynamics/barrowman.py`, put the build-up in its place, rewrite
§model:aerodynamics:coefficients around it.

- **Effort:** medium-high. P1+P2+P3 plus the build-up, plus removing a tested helper and migrating
  its caller and every scenario fixture.
- **LaTeX:** §model:aerodynamics:coefficients rewritten entirely; nomenclature gains `R`, `beta`,
  `f_B`, `f_N`, `Gamma_c`; the Barrowman entry disappears from the derivation and has to be
  re-recorded under "rejected options" to keep the history.
- **Code:** `barrowman.py` deleted/replaced, `linearized.py`'s config feed, `config/rocket.py`,
  `protocols.py`, `flight.py`, atmosphere viscosity, all aero tests.
- **Risk:** highest, and the premise is wrong. §3 and §7 show the techdoc's lift method **is**
  Barrowman plus six extensions, and the project's existing helper already matches the user's own
  LIFT files exactly. "Replacing Barrowman" mostly means deleting working, tested code in order to
  re-derive its own equations under a different name. It is also a one-way door: 7 geometry keys
  become a full component tree, so nothing runs until every fixture is rewritten.
- **Verdict:** reject.

### Option B — a new sibling registered adapter `aerodynamics.openrocket`

`models/aerodynamics/openrocket.py` implementing `AeroModel`, computing the build-up live on every
call, registered alongside `linearized` and `tabulated`; Barrowman stays.

- **Effort:** high. P1+P2+P3, plus a `FlowState` protocol change to carry `Re` (or altitude plus an
  atmosphere handle), plus live evaluation of ~25 Mach-branched formulas, plus registry/config/
  selection plumbing, plus performance work — this runs inside the RHS, per integration step, per
  ensemble member.
- **LaTeX:** a new `\paragraph` under §model:aerodynamics:coeffs carrying roughly §2+§4 of this
  document, plus nomenclature; the Barrowman paragraph keeps its (corrected) marker.
- **Code:** new `openrocket.py` (large), `protocols.py` (`FlowState`), `registry.py`,
  `config/rocket.py` + `selection.py`, `flight.py`, atmosphere viscosity, tests.
- **Risk:** medium-high. The `FlowState` change touches a seam every aero adapter implements. A
  branch-heavy, data-table-driven computation lands on the hot path of a vectorised ensemble
  integrator. And there is no intermediate state where anything is usable — it is all or nothing.
- **Upside:** the only option where `C_X0` responds to live altitude (true `Re`), and the only one
  where a future airbrake (`ControlState`) can change drag during a run.

### Option C — two-layer: an OpenRocket *source* subpackage feeding the existing adapters (RECOMMENDED)

Follow the seam distinction the project already made and the user already approved (§22 D3:
Barrowman is a **source** of coefficients, a pure helper, deliberately *not* an `AeroModel`):

1. **`models/aerodynamics/openrocket/` — a pure, un-registered source subpackage.** Input: the new
   component geometry (P1) plus a flow condition. Output: `C_X0` over a Mach sweep, plus
   `C_Na(Ma)` and `x_cp(Ma)`. Split internally so each formula of §2/§3/§4 is independently
   testable (`friction.py`, `nose_wave.py`, `transitions.py`, `fins.py`, `base.py`,
   `parasitic.py`, `normal_force.py`). No protocol change, no registry entry, no hot path.
2. **Consume it through the adapters that already exist.** The Mach-swept `C_X0` curve is exactly
   the data `TabulatedAero` is blocked on; the `(C_Na, x_cp)` pair is exactly what
   `LinearizedAeroConfig` already takes from `barrowman.py`. M1 therefore gets Mach-dependent drag
   with **zero** changes to `protocols.py`, `flight.py`'s wiring, or the registry.
3. **Promote to a live adapter later, if it earns it** — once `FlowState` carries `Re` (M2-era,
   when altitude plumbing has to change anyway) or an airbrake needs `ControlState`. Option B
   becomes a planned follow-on stage, not a rejected path.

- **Effort:** medium. P1+P2+P3 plus the build-up, but **no seam change and no hot-path work**. Each
  component formula lands as its own small TDD unit, and the three MATLAB vehicles become three
  cross-check fixtures.
- **LaTeX:** one new `\paragraph` under §model:aerodynamics:coeffs describing the build-up as a
  third coefficient *source* (peer of "Linearized" and "from body geometry"), with §4's transition
  asymmetry called out; the stale `\notsim` markers at :4/:117/:144/:167 corrected; new
  nomenclature (`R`, `beta`, `f_B`, `f_N`, `Gamma_c`, `Gamma_L`, `R_s`). The existing Barrowman
  paragraph is kept and **re-framed** as the cheap analytic tier — honest, since §3 shows it is
  this same method's small-angle, incompressible, no-transition limit.
- **Code:** new subpackage; `config/rocket.py` geometry schema; atmosphere viscosity; a small
  build-time path turning geometry into the table. `protocols.py` and `registry.py` untouched.
- **Risk:** low-medium. Residual risks: (i) a Mach-only table bakes in one `Re`, i.e. one altitude
  — but §7 shows `flight.py` *already* fixes the atmosphere at one altitude, so this costs nothing
  today and becomes a recorded debt the day that changes; (ii) base drag depends on
  burning/coasting (§2.5), so the table needs two variants or a burn flag — a small explicit design
  detail, not a surprise.
- **Bonus:** closes two existing open items — `TabulatedAero`'s "(b) blocked on data" status, and
  `atmosphere.tex`'s viscosity "reserved formula with no consumer".

**Recommendation: Option C**, with Option B named as its planned follow-on rather than its
competitor. It respects the seam decision the user already approved for Barrowman (D3), it is the
only option that produces usable M1 value before the whole method is finished, and it keeps
Barrowman where §3 shows it belongs — as the degenerate limit of the same method, not a rival to
be deleted.

## 10. Open questions for the user

Stress-test questions for the grilling round; none should be silently resolved.

- **Q1 (data, blocks the nose term).** The `C_3` nose-shape drag curves of (B.9) are not printed in
  the techdoc. Source them from OpenRocket's own data files / Stoney's report, or accept the
  MATLAB's unverified 9-point table as a provisional input with a recorded caveat? Related: is the
  real nose a Von Karman / LD-Haack? (The `C = 0` Haack formula in the scripts suggests yes.)
- **Q2 (D7 boundary).** Confirm the §8.3 scope line. In particular: **is static margin wanted as an
  M1 deliverable?** If yes, `mass.tex`'s uncoded centre-of-mass travel must be scoped with it.
- **Q3 (modelling).** Fixed-`Re` Mach table (option C) vs live `Re` (option B)? Today `flight.py`
  fixes the atmosphere at a reference altitude anyway, so the two are currently indistinguishable
  in output — the question is whether to pay for B now or when altitude plumbing changes.
- **Q4 (source ambiguity).** `A_base` in (3.88) for a boattail: the annulus `pi/4(d_1^2-d_2^2)`
  (the MATLAB's reading, and the one consistent with the zero-length limit) or the aft area? One
  look at OpenRocket's source settles it.
- **Q5 (scope of the MATLAB).** Confirm the **original 0.1–0.7 block is discarded** (§6.1) rather
  than kept as a second selectable source. The two methods disagree at the `M = 0.7` join by an
  amount the scripts themselves print.
- **Q6 (reference area).** Which `d_ref`/`S_ref` for the flared vehicle — the main tube (8 cm, what
  the DRAG scripts use) or the maximum diameter (10.3 cm, what the techdoc's caliber definition and
  the increase-D LIFT script use)? §6.8: the user's own files disagree with each other.
- **Q7 (geometry schema).** P1 is the biggest shared cost. A full OpenRocket-like component tree
  (nose / tube / transition / fin set / lug, ordered, each with its own fields), or a deliberately
  narrower fixed layout? This decides how much of `config/` changes and whether
  `Rocket.geometry: dict[str, float]` survives at all.
- **Q8 (validation oracle).** The three MATLAB vehicles are the natural cross-check fixtures, but
  §6.1 means only their OpenRocket blocks are usable as expected values. Can the user produce
  OpenRocket's own output for the same three vehicles (a `.ork` file)? That turns validation from
  "matches our own transcription" into a real independent cross-check.

## Appendix: cached source facts (do not re-read the PDF for these)

Recorded so later rounds and the implementing developer do not have to re-open `techdoc.pdf`.

- Page offset: `PDF page = thesis page + 9`.
- Drag build-up: thesis §3.4, p.41–53 = PDF 50–62. Total: (3.97).
- Skin friction: (3.77)–(3.85), p.43–46 = PDF 52–55. Roughness menu: Table 3.2, p.44 = PDF 53.
- Nose/shoulder/boattail pressure drag: (3.86)–(3.88), p.47–49 = PDF 56–58.
- Fin pressure drag: (3.89)–(3.93), p.49–50 = PDF 58–59.
- Base drag: (3.94), p.50 = PDF 59. Motor-area subtraction: p.51 = PDF 60.
- Parasitic/launch lug: (3.95)–(3.96), p.52 = PDF 61.
- AoA axial scaling: described in words only, p.53 = PDF 62 (1 at 0 deg, 1.3 at 17 deg, 0 at
  90 deg, zero derivative at all three). **No printed coefficients.**
- Transonic nose wave drag: App. B, p.108–112 = PDF 117–121. (B.1)/(B.2) stagnation,
  (B.3)–(B.6) conical, (B.7)/(B.9) data-curve route, (B.8) ogive factor.
- Normal force, bodies: (3.15)–(3.29), p.21–25 = PDF 30–34. Galejs body lift: (3.26)/(3.27),
  p.24 = PDF 33. Component CP: (3.28).
- Normal force, fins: (3.30)–(3.56), p.25–34 = PDF 34–43. Subsonic single fin: (3.40), p.29 =
  PDF 38. Multi-fin `N/2`: (3.53). Fin–fin interference table: (3.54), p.34 = PDF 43. Fin–body
  interference: (3.56).
- Pitch damping: (3.57)–(3.59), p.35 = PDF 44.
- Velocity regions, `beta`, Prandtl factor, `f_B`: §3.1.2–3.1.3, p.18–20 = PDF 27–29.
- Interference drag and fin-tip vortices are **excluded by the method**: §3.4 opening, p.41 =
  PDF 50.
- Boundary layer is **fully turbulent by assumption**: §3.4.1, p.43 = PDF 52.
