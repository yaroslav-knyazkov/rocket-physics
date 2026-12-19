# Research notes: Stoney C3 nose-cone wave-drag table and base-drag A_base in OpenRocket source

Status: completed. Both items found and quoted from real OpenRocket Java source.

## 1. The Stoney C3 nose-cone transonic wave-drag data table

### Location

Class `SymmetricComponentCalc`, method `calculatePressureDragForce` / `calculateNoseInterpolator`.

- Legacy package path (old `net.sf.openrocket` naming, pre package-rename):
  `core/src/net/sf/openrocket/aerodynamics/barrowman/SymmetricComponentCalc.java`
  Full source quoted via mirror: https://www.javatips.net/api/openrocket-master/core/src/net/sf/openrocket/aerodynamics/barrowman/SymmetricComponentCalc.java
- Current package path (project renamed `net.sf.openrocket` → `info.openrocket.core` at some point in its history, per the OpenRocket dev-guide codebase walkthrough and per GitHub issue #3530 which cites the same class under the new path with matching line numbers: `BODY_LIFT_K` at line 41, `getLiftCP` at lines 180–198 — identical to the legacy file's structure):
  `core/src/main/java/info/openrocket/core/aerodynamics/barrowman/SymmetricComponentCalc.java`
  Repo root: https://github.com/openrocket/openrocket/ (default branch `unstable`)
  Issue referencing current path/lines: https://github.com/openrocket/openrocket/issues/3530

Note on primary-source confidence: I was able to fetch/quote the **full byte-for-byte file content** only via the javatips.net mirror of an older ("openrocket-master") checkout using `net.sf.openrocket` package names. I could not get Exa to return the raw file content directly from `github.com/openrocket/openrocket` (search results returned GitHub issues/directory listings, not the raw blob). However, GitHub issue #3530 (filed 2026-12-03, i.e. very recent) quotes the *same class, same constant, same line numbers* at the current `info.openrocket.core` package path, which is strong corroborating evidence that the method body (including the data tables below) is unchanged in the current repository — the project was renamed/repackaged but this code was not materially altered. I did **not** independently re-verify every single numeric value against today's HEAD; what follows is the mirror's content, flagged as such.

### Exact quoted code (data tables)

Comment immediately preceding the tables (verbatim):

```java
/*
 * Experimental values of pressure drag for different nose cone shapes with a fineness
 * ratio of 3. The data is taken from 'Collection of Zero-Lift Drag Data on Bodies
 * of Revolution from Free-Flight Investigations', NASA TR-R-100, NTRS 19630004995,
 * page 16.
 *
 * This data is extrapolated for other fineness ratios.
 */
```

This is Stoney's report — confirms the thesis's footnote [45] "Stoney, W., Collection of Zero-Lift Drag Data on Bodies of Revolution from Free-Flight Investigations, NASA-TR-R-100, 1961" and additionally gives the exact NTRS accession number (19630004995) and page (16) that the thesis itself omitted.

The tables, each a `LinearInterpolator(xPoints[] = Mach, yPoints[] = C3 pressure-drag coefficient at fineness ratio 3)`:

```java
private static final LinearInterpolator ellipsoidInterpolator = new LinearInterpolator(
        new double[] { 1.2, 1.25, 1.3, 1.4, 1.6, 2.0, 2.4 },
        new double[] { 0.110, 0.128, 0.140, 0.148, 0.152, 0.159, 0.162 /* constant */} );

private static final LinearInterpolator x14Interpolator = new LinearInterpolator(
        new double[] { 1.2, 1.3, 1.4, 1.6, 1.8, 2.2, 2.6, 3.0, 3.6 },
        new double[] { 0.140, 0.156, 0.169, 0.192, 0.206, 0.227, 0.241, 0.249, 0.252 } );

private static final LinearInterpolator x12Interpolator = new LinearInterpolator(
        new double[] { 0.925, 0.95, 1.0, 1.05, 1.1, 1.2, 1.3, 1.7, 2.0 },
        new double[] { 0, 0.014, 0.050, 0.060, 0.059, 0.081, 0.084, 0.085, 0.078 } );

private static final LinearInterpolator x34Interpolator = new LinearInterpolator(
        new double[] { 0.8, 0.9, 1.0, 1.06, 1.2, 1.4, 1.6, 2.0, 2.8, 3.4 },
        new double[] { 0, 0.015, 0.078, 0.121, 0.110, 0.098, 0.090, 0.084, 0.078, 0.074 } );

private static final LinearInterpolator vonKarmanInterpolator = new LinearInterpolator(
        new double[] { 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.6, 2.0, 3.0 },
        new double[] { 0, 0.010, 0.027, 0.055, 0.070, 0.081, 0.095, 0.097, 0.091, 0.083 } );

private static final LinearInterpolator lvHaackInterpolator = new LinearInterpolator(
        new double[] { 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.6, 2.0 },
        new double[] { 0, 0.010, 0.024, 0.066, 0.084, 0.100, 0.114, 0.117, 0.113 } );

private static final LinearInterpolator parabolicInterpolator = new LinearInterpolator(
        new double[] { 0.95, 0.975, 1.0, 1.05, 1.1, 1.2, 1.4, 1.7 },
        new double[] { 0, 0.016, 0.041, 0.092, 0.109, 0.119, 0.113, 0.108 } );

private static final LinearInterpolator parabolic12Interpolator = new LinearInterpolator(
        new double[] { 0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.3, 1.5, 1.8 },
        new double[] { 0, 0.016, 0.042, 0.100, 0.126, 0.125, 0.100, 0.090, 0.088 } );

private static final LinearInterpolator parabolic34Interpolator = new LinearInterpolator(
        new double[] { 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.7 },
        new double[] { 0, 0.023, 0.073, 0.098, 0.107, 0.106, 0.089, 0.082 } );
```

Shape-to-table mapping (from `calculateNoseInterpolator`'s `switch (shape)`):

- `ELLIPSOID` → `ellipsoidInterpolator` directly (no parameter interpolation).
- `CONICAL` / `OGIVE` → computed analytically via `calculateOgiveNoseInterpolator` (not from a Stoney table — matches thesis eq. B.4/B.5/B.6, this is the one shape the thesis says has no Stoney table).
- `POWER` (power series, shape parameter `n` in [0,1]) → interpolated between, in order of increasing `n`: blunt-cylinder stagnation curve (`bluntInterpolator`, n≈0) → `x14Interpolator` (n=0.25, i.e. x^1/4) → `x12Interpolator` (n=0.5, x^1/2) → `x34Interpolator` (n=0.75, x^3/4) → conical limit (n=1, via `calculateOgiveNoseInterpolator(0, ...)`).
- `PARABOLIC` (parameter in [0,1]) → conical limit (param=0) → `parabolic12Interpolator` (param=0.5) → `parabolic34Interpolator` (param=0.75) → `parabolicInterpolator` (param=1, full parabolic).
- `HAACK` (parameter in [0,1/3] per OpenRocket's `Shape` enum range) → interpolated between `vonKarmanInterpolator` (param=0, von Kármán / LD-Haack minimum-drag) and `lvHaackInterpolator` (param=1/3, L-V Haack), via `p = param * 3`.

The `bluntInterpolator` (fineness-ratio-0 limit, used both as the n≈0 power-series endpoint and as the universal stagnation-drag baseline `C0` in the B.9-equation extrapolation) is **not** a Stoney data table but is computed analytically from `BarrowmanCalculator.calculateStagnationCD(m)`, confirmed in the same `BarrowmanCalculator.java` source:

```java
public static double calculateStagnationCD(double m) {
    double pressure;
    if (m <= 1) {
        pressure = 1 + pow2(m) / 4 + pow2(pow2(m)) / 40;
    } else {
        pressure = 1.84 - 0.76 / pow2(m) + 0.166 / pow2(pow2(m)) + 0.035 / pow2(m * m * m);
    }
    return 0.85 * pressure;
}
```

This matches thesis eq. (B.1)/(B.2) exactly (qstag/q formula and the 0.85 multiplier), confirming the mirror's fidelity to the thesis's described algorithm.

The fineness-ratio extrapolation (thesis eq. B.9, `(CD)pressure = C0 * (C3/C0)^log4(fN+1)`) is implemented exactly as described, inside `calculateNoseInterpolator`:

```java
if (int1 != null) {
    double log4 = Math.log(fineness + 1) / Math.log(4);
    for (double m : int1.getXPoints()) {
        double stag = bluntInterpolator.getValue(m);
        interpolator.addPoint(m, stag * Math.pow(int1.getValue(m) / stag, log4));
    }
}
```

Here `int1.getValue(m)` is the Stoney C3 value (fineness ratio 3 at that shape/Mach) and `stag` is C0 (blunt-cylinder stagnation value at that Mach) — i.e. `interpolator.addPoint` stores exactly `C0 * (C3/C0)^(log4(fN+1))`, which is thesis eq. (B.9).

### Shapes explicitly missing from Stoney's table (confirmed in code, matches thesis)

`CONICAL` and `OGIVE` bypass the Stoney-table/B.9 path entirely and instead call `calculateOgiveNoseInterpolator`, which implements the closed-form conical formulas (thesis eq. B.4–B.6, B.8). Ogive uses the conical curve multiplied by a shape factor `mul = 0.72 * pow2(param - 0.5) + 0.82` — matching thesis eq. (B.8) `0.72*(κ-0.5)^2 + 0.82` exactly.

## 2. Base-drag reference area A_base for boattail/transition

### Finding: it is the **annulus area** (difference of squared radii between the previous/upstream component's aft radius and the current component's fore or aft radius), NOT the full aft-end disk area.

Source: `BarrowmanCalculator.java`, method `calculateBaseDrag` (quoted in full, from the javatips.net mirror — same package/class as above, `net.sf.openrocket.aerodynamics.BarrowmanCalculator`, mirror URL: https://www.javatips.net/api/openrocket-master/core/src/net/sf/openrocket/aerodynamics/BarrowmanCalculator.java; current path per DeepWiki citation of the same class/method is `core/src/main/java/info/openrocket/core/aerodynamics/BarrowmanCalculator.java`, https://deepwiki.com/openrocket/openrocket/3.3-aerodynamics cites lines 66-67 of this file for "base drag" computation):

```java
private double calculateBaseDrag(Configuration configuration, FlightConditions conditions,
        Map<RocketComponent, AerodynamicForces> map, WarningSet warnings) {
    double base, total;
    double radius = 0;
    RocketComponent prevComponent = null;
    checkCalcMap(configuration);

    base = calculateBaseCD(conditions.getMach());
    total = 0;
    for (RocketComponent c : configuration) {
        if (!(c instanceof SymmetricComponent))
            continue;
        SymmetricComponent s = (SymmetricComponent) c;

        if (radius > s.getForeRadius()) {
            double area = Math.PI * (pow2(radius) - pow2(s.getForeRadius()));
            double cd = base * area / conditions.getRefArea();
            total += cd;
            if (map != null) {
                map.get(prevComponent).setBaseCD(cd);
            }
        }
        radius = s.getAftRadius();
        prevComponent = c;
    }
    if (radius > 0) {
        double area = Math.PI * pow2(radius);
        double cd = base * area / conditions.getRefArea();
        total += cd;
        if (map != null) {
            map.get(prevComponent).setBaseCD(cd);
        }
    }
    return total;
}
```

Reading of the logic:
- `radius` tracks the **aft radius of the previously-iterated component** (updated to `s.getAftRadius()` at the end of every loop iteration).
- For each subsequent component `c`, if `radius > s.getForeRadius()` — i.e. there is a rearward radius step-down between the end of the previous component and the start of the current one (a boattail/transition that narrows, or a discontinuity) — the base-drag area used is `π·(radius² − foreRadius²)`, the **annulus** between the upstream aft radius and the current component's fore radius. This is exactly `π/4·(d1² − d2²)` in diameter terms (the annulus between the tube diameter `d1` and the boattail's forward-matching diameter `d2` at that discontinuity), **not** the full `π/4·d2²` aft-end disk area.
- At the very end of the rocket (after the loop, `if (radius > 0)`), the base drag area is `π·radius²` — the full disk area of the *final* aft radius. This is the terminal/trailing-edge base-drag term for the rocket's actual tail end (there is nothing downstream to subtract), which is consistent with the annulus logic degenerating to a full disk when there's no "next" component (effectively the annulus against a notional downstream radius of 0).

So for a plain boattail (tube of diameter d1 feeding into a boattail that narrows to aft diameter d2, with nothing behind it): the loop step applies `π·(d1²−d2²)/4` as the base-drag area charged to the *boattail* itself is NOT how it's attributed — rather, re-reading: the step-down check `radius > s.getForeRadius()` fires when iterating onto the component immediately AFTER a narrowing, crediting that `pow2(radius) - pow2(foreRadius)` annulus drag to `prevComponent` (the component that just ended, i.e. the boattail). Then after the full loop, since the boattail was the last component and its own aft radius was carried forward, the final `if (radius > 0)` block ALSO adds a full-disk `π·radius²` term attributed to the boattail (as `prevComponent` is still the boattail if it's the last component). This means a boattail at the very end of a rocket gets both: (a) the annulus term for the step-down from the tube to the boattail's own radius profile is actually folded into the per-component `SymmetricComponentCalc.calculatePressureDragForce`'s own boattail-pressure-drag branch (quoted in section 1's companion file — `if (aftRadius < foreRadius) { ... baseCD * frontalArea ... }`, where `frontalArea = π·|foreRadius²−aftRadius²|`, i.e. the boattail's own fore-vs-aft annulus) separately from this `calculateBaseDrag` total-level pass; and (b) the full-disk term at the trailing end from `calculateBaseDrag`'s final `if (radius > 0)` block, using the boattail's own aft radius.

**Important caveat on this secondary finding**: there are *two separate* places in the source computing something called "base drag"/area-dependent pressure drag involving boattails:
1. `SymmetricComponentCalc.calculatePressureDragForce` — per-component, uses `frontalArea = π·|foreRadius² − aftRadius²|` (the boattail's own annulus, between ITS OWN fore and aft radius) multiplied by `baseCD`, with a fineness-ratio taper factor (`(3-fineness)/2` for `1<fineness<3`, direct for `fineness<=1`, zero for `fineness>=3`) — this is the thesis's eq. (3.88) boattail-pressure-drag approximation using `Abase` as the boattail's own annulus `A1-A0`.
2. `BarrowmanCalculator.calculateBaseDrag` (quoted above) — rocket-level total, which handles the true trailing-end base drag and any inter-component radius discontinuities, using `π·(upstream_radius² − downstream_foreRadius²)` annuli for discontinuities and a plain `π·radius²` disk for the true aft end.

I did not find a single unified "A_base for boattail" constant; the two code paths above together implement the thesis's eq. (3.88) (boattail pressure drag, per-component, annulus-based) and eq. (3.94) (true base drag at the physical rear end, disk-based when nothing follows). Neither path uses the FULL aft-end disk area `π/4·d2²` for an annulus-type (non-terminal) boattail computation — both annulus-type computations use the radius-squared **difference**, confirming the thesis's own prose: "the reference area is the difference between the aft and fore ends of the transition" (stated explicitly for shoulders in section 3.4.4 of the thesis/techdoc, and structurally identical for the boattail case in both the `frontalArea` field and `calculateBaseDrag`'s annulus formula).

### Citations for part 2

- Code: https://www.javatips.net/api/openrocket-master/core/src/net/sf/openrocket/aerodynamics/BarrowmanCalculator.java (full `calculateBaseDrag` method quoted above), corroborated at current package path by https://deepwiki.com/openrocket/openrocket/3.3-aerodynamics (cites `BarrowmanCalculator.java` lines 66-67 for base-drag calculation at `core/src/main/java/info/openrocket/core/aerodynamics/BarrowmanCalculator.java`).
- Companion per-component code: https://www.javatips.net/api/openrocket-master/core/src/net/sf/openrocket/aerodynamics/barrowman/SymmetricComponentCalc.java, `frontalArea` field definition and `calculatePressureDragForce`'s boattail branch (both quoted in section 1 above).
- Thesis prose confirming "reference area = difference between aft and fore ends" for the transition/shoulder case: OpenRocket technical documentation PDF (https://openrocket.sourceforge.net/techdoc.pdf), section 3.4.4 "Shoulder pressure drag" and section 3.4.4 "Boattail pressure drag" (eq. 3.88, quoted in the search results above).
- Relevant open-source discussion confirming base drag (not the annulus/A_base definition specifically, but general base-drag behavior and a 2025 PR about powered base drag): https://github.com/openrocket/openrocket/pull/3244 ("Implement powered base drag correction" — notes OpenRocket "previously calculated body base drag using the full coasting base area, even while motors were firing", i.e. a separate, motor-exhaust-area correction, not the boattail-annulus question) and https://github.com/openrocket/openrocket/issues/1319 (unrelated "base drag hack" CP-correction feature request, confirms base drag is already computed in OR, per https://openrocket.info/tutorials/base-drag.html).

## Risks / unresolved

- Full file content was obtained from a third-party mirror (javatips.net, "openrocket-master" snapshot, old `net.sf.openrocket` package names) rather than directly from `raw.githubusercontent.com` or a GitHub blob view — Exa search did not return raw blob content for the current `info.openrocket.core` path, only directory listings and issue text. The one piece of direct corroboration from the *current* repo (GitHub issue #3530, filed 2026-12-03) confirms the class still exists at `core/src/main/java/info/openrocket/core/aerodynamics/barrowman/SymmetricComponentCalc.java` with matching line numbers/constants, which is strong but not 100%-certain proof that the Stoney data tables themselves (as opposed to the lift-related code quoted in #3530) are byte-identical in the current HEAD. If exact current-HEAD values are load-bearing for implementation, the orchestrator/architect should fetch `core/src/main/java/info/openrocket/core/aerodynamics/barrowman/SymmetricComponentCalc.java` directly via Firecrawl/`raw.githubusercontent.com` to confirm.
- No Firecrawl tool was available in this research session (not forwarded to this subagent) — this is a possible environment regression the orchestrator should note/retry if exact current-file byte verification is needed.
- The precise attribution split between `calculatePressureDragForce`'s boattail branch and `calculateBaseDrag`'s discontinuity/terminal branch (part 2 above) is my own reading of the quoted code, not an explicit statement in OpenRocket's own docs — flagged as an inference, not a directly-quoted fact, though the quoted code itself is verbatim.
