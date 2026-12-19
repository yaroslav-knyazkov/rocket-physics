"""The single home of every numerical tolerance used by this test suite (§10).

No test may define a tolerance locally — import the family constant you need from here instead.
Loosening a tolerance is then a one-line, reviewable diff in this file, not a quiet edit buried
inside a test.

Five families from §10/RP-001, tightest to loosest:
  ANALYTIC         closed-form oracles (vacuum ballistic, const-thrust, ...).
  REGRESSION       committed golden trajectories.
  CROSSCHECK_V1    differential tests against rocket-physics v1 (opt-in, marker `crosscheck`).
  VALIDATION_FX27  real fx27 reference numbers (opt-in, marker `validation`); percent-level and
                   oracle-dependent — individual validation tests may loosen further, but never
                   tighten past this ceiling without updating it here.
  PERF             wall-clock budgets (opt-in, marker `perf`), in seconds.

Added since (still "one visible home per tolerance", §10's actual requirement — the file is not
capped at exactly five entries forever):
  RK4_EVENT_TIME   event-time refinement accuracy at a practical grid density (RP-005) — see its
                   own docstring for why this cannot be ANALYTIC-grade with the current design.
  FLOAT_EPSILON    pure floating-point representation slop in a test's own arithmetic (e.g. a
                   `<=` comparison after float addition) — not a claim about physical accuracy.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ToleranceSpec:
    """A named numerical tolerance. Exactly one of `rtol`/`atol` is expected to be set for most
    families, but both may be provided where `numpy.testing.assert_allclose`-style combination is
    useful."""

    rtol: float | None
    atol: float | None
    description: str


ANALYTIC = ToleranceSpec(
    rtol=1e-10,
    atol=None,
    description="relative tolerance vs closed-form analytic solutions (§10)",
)

REGRESSION = ToleranceSpec(
    rtol=1e-8,
    atol=None,
    description="relative tolerance vs committed golden trajectories (§10)",
)

CROSSCHECK_V1 = ToleranceSpec(
    rtol=None,
    atol=1e-6,
    description="absolute tolerance on apogee (metres) vs rocket-physics v1 (§10)",
)

VALIDATION_FX27 = ToleranceSpec(
    rtol=1e-2,
    atol=None,
    description=(
        "percent-level relative ceiling vs fx27 reference data; oracle-dependent, far looser "
        "against real flight data (§10)"
    ),
)

# Wall-clock performance budgets (§10), in seconds. Not an accuracy tolerance, but kept in the
# same single-home file so a budget change is equally visible.
PERF: dict[str, float] = {
    "flight_6dof_60s_1khz_seconds": 2.0,
    "monte_carlo_1000_100hz_seconds": 60.0,
    "apogee_targeting_50_flights_seconds": 60.0,
    "import_rocket_physics_seconds": 0.150,
}

RK4_EVENT_TIME = ToleranceSpec(
    rtol=None,
    atol=1e-4,
    description=(
        "FixedStepRK4 event-time refinement vs an analytically known root, at a practical "
        "(non-ANALYTIC-grade) grid density. Linear interpolation of y between RK4 step "
        "endpoints (numerics/events.py) is lower-order than RK4's own O(h^4) state "
        "convergence, so this cannot reach ANALYTIC's 1e-10 without an impractically fine "
        "grid — tightening it for real means a higher-order interpolation scheme, not a "
        "number change here."
    ),
)

CROSSCHECK_OPENROCKET = ToleranceSpec(
    rtol=1e-6,
    atol=None,
    description=(
        "relative tolerance for formula-equivalence and term-level transcription comparisons "
        "of the OpenRocket-style aerodynamics build-up (architecture-openrocket-aero §12.5)"
    ),
)

OPENROCKET_TABLE_INTERPOLATION = ToleranceSpec(
    rtol=3e-3,
    atol=None,
    description=(
        "relative error of linear interpolation in DEFAULT_MACH_GRID against the exact "
        "build-up, away from the curve's genuine step discontinuities (measured 7e-4 at the "
        "default grid; a 0.05-step grid gives ~1e-2 in the transonic cells)"
    ),
)

POINT_VECTOR_VS_OLD = ToleranceSpec(
    rtol=1e-9,
    atol=1e-5,
    description=(
        "vector point mass vs the V/theta/psi point mass on flat Earth, same 0.01 s grid, "
        "elevation <= 89 degrees (architecture-eci-frames §10): rtol for the rail-exit speed, "
        "atol (m, m/s) for position and speed over the whole flight"
    ),
)

POINT_LANDING_POSITION = ToleranceSpec(
    rtol=None,
    atol=0.1,
    description=(
        "landing point of the vector point mass at 0.01 s vs an independent scipy integration "
        "(measured 0.05 m at 84 degrees; the rest is how RK4 steps over the kinks of the thrust "
        "and mass-flow curves, architecture-eci-frames §10)"
    ),
)

POINT_LANDING_TIME = ToleranceSpec(
    rtol=None,
    atol=5e-3,
    description="landing time of the vector point mass at 0.01 s vs the same scipy reference (s)",
)

FLOAT_EPSILON = ToleranceSpec(
    rtol=None,
    atol=1e-9,
    description=(
        "pure floating-point representation slop in a test's own arithmetic (e.g. a boundary "
        "`<=` comparison after float addition) — not a claim about physical or numerical-"
        "method accuracy, so it does not belong to any of the five families above."
    ),
)
