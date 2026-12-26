# OpenRocket supersonic aerodynamics - research notes

STATUS: BLOCKED. No web tool (Context7, Firecrawl, Exa) was available in this session, and WebFetch/WebSearch are forbidden
in this project. No local copy of the thesis or the Java source exists in the repo (Glob found none). Nothing below is
confirmed from a primary source. Items marked UNVERIFIED are recollection from model memory and must not be used
as facts until checked against the sources.

Primary sources to check (not read in this session):
- Niskanen, "Development of an Open Source model rocket simulation software" (2009), section 3, Barrowman aerodynamics.
- OpenRocket Technical Documentation (techdoc.pdf), same chapter.
- https://github.com/openrocket/openrocket - core/src/net/sf/openrocket/aerodynamics/barrowman/ (FinSetCalc.java,
  SymmetricComponentCalc.java, BarrowmanCalculator.java).

## Q1. Transonic fin C_Na, Ma 1 to 1.5
UNVERIFIED recollection: FinSetCalc interpolates linearly in Mach between the value at Ma=1 and the value at Ma=1.5
(matches the developer's current approach). Equation numbers, method names and line excerpts NOT confirmed.

## Q2. Supersonic fin K_1, K_2, K_3
UNVERIFIED recollection (Busemann second-order, beta = sqrt(Ma^2 - 1) in supersonic):
K_1 = 2/beta,
K_2 = ((gamma+1) Ma^4 - 4 beta^2) / (4 beta^4),
K_3 = ((gamma+1) Ma^8 + (2 gamma^2 - 7 gamma - 5) Ma^6 + 10 (gamma+1) Ma^4 + 8) / (6 beta^7),
with C_Na = (A_fin/A_ref) (K_1 + K_2 alpha + K_3 alpha^2). Exact coefficients, equation numbers and the code
that applies them are NOT confirmed. Verify before use.

## Q3. Fin CP vs Mach (eqs. 3.35/3.36)
NOT RECALLED with enough confidence to state. Needs reading of the thesis and FinSetCalc.java.

## Q4. Body/nose above Ma 1
UNVERIFIED recollection: SymmetricComponentCalc uses slender-body theory, C_Na = 2 (A_end - A_start)/A_ref, with CP from
volume-based formula; no Mach term. Body-lift-at-incidence term (separate body lift/crossflow) not confirmed.

## Q5. Axial/drag correction vs angle of attack
NOT RECALLED with enough confidence. Needs thesis section on drag at angle of attack and the corresponding
BarrowmanCalculator code.

## Next step
Orchestrator should do the reads itself (it has Firecrawl/Exa if the subagent environment lacks them), e.g. scrape the
GitHub raw files for FinSetCalc.java, SymmetricComponentCalc.java, BarrowmanCalculator.java and the thesis PDF.
