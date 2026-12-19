"""FixedStepRK4: vectorised fixed-step RK4, the production Integrator adapter (§9 D2 option c).

Seam: `FixedStepRK4().integrate(rhs, y0, t_grid, event_fns=...)`.
"""

import numpy as np
import pytest
from tolerances import ANALYTIC, RK4_EVENT_TIME

from rocket_physics.errors import StepFailure
from rocket_physics.numerics.rk4 import FixedStepRK4


def _exponential_decay_rhs(t: float, y: np.ndarray) -> np.ndarray:
    return -2.0 * y  # dy/dt = -2y -> y(t) = y0 * exp(-2t)


def test_rk4_matches_the_closed_form_exponential_decay_closely() -> None:
    y0 = np.array([[1.0]])
    # 501 points comfortably drives RK4's O(h^4) error below ANALYTIC.rtol (§10) — no separate,
    # looser tolerance needed for this check.
    t_grid = np.linspace(0.0, 1.0, 501)
    result = FixedStepRK4().integrate(_exponential_decay_rhs, y0, t_grid)
    expected = np.exp(-2.0 * t_grid)
    np.testing.assert_allclose(result.y[0, :, 0], expected, rtol=ANALYTIC.rtol)


def test_rk4_convergence_order_is_fourth() -> None:
    # Halving the step divides a 4th-order method's error by ~2**4 = 16 on a linear ODE.
    y0 = np.array([[1.0]])

    def error_at(n_steps: int) -> float:
        t_grid = np.linspace(0.0, 1.0, n_steps + 1)
        result = FixedStepRK4().integrate(_exponential_decay_rhs, y0, t_grid)
        return abs(result.y[0, -1, 0] - np.exp(-2.0))

    coarse_error = error_at(8)
    fine_error = error_at(16)
    ratio = coarse_error / fine_error
    assert 12.0 < ratio < 20.0


def test_rk4_batch_integration_matches_integrating_each_member_alone() -> None:
    # D3's mandatory property is exact here, not approximate: the same vectorised arithmetic
    # applied to one member of a batch is bit-for-bit the same as applying it alone (confirmed:
    # no tolerance needed), so there is nothing to source from tests/tolerances.py.
    t_grid = np.linspace(0.0, 1.0, 11)
    y0_batch = np.array([[1.0], [2.0], [0.5]])
    batch_result = FixedStepRK4().integrate(_exponential_decay_rhs, y0_batch, t_grid)
    for i in range(3):
        single_result = FixedStepRK4().integrate(
            _exponential_decay_rhs, y0_batch[i : i + 1], t_grid
        )
        np.testing.assert_array_equal(batch_result.y[i], single_result.y[0])


def test_rk4_raises_step_failure_with_state_attached_on_a_diverging_rhs() -> None:
    def blow_up_rhs(t: float, y: np.ndarray) -> np.ndarray:
        return np.full_like(y, np.inf)

    y0 = np.array([[1.0]])
    t_grid = np.linspace(0.0, 1.0, 5)
    with pytest.raises(StepFailure) as exc_info:
        FixedStepRK4().integrate(blow_up_rhs, y0, t_grid)
    assert hasattr(exc_info.value, "state")


def test_rk4_completes_normally_when_the_rhs_clamps_out_of_domain_input() -> None:
    # §10: "The RHS must never raise on out-of-domain input... it clamps and records a warning
    # channel in the result." The clamping/warning-recording itself is the RHS's job (a model
    # concern, e.g. dynamics/translational.py); the integrator's job — what this test actually
    # exercises — is to keep integrating a clamped-but-finite derivative without choking, same
    # as any other smooth RHS.
    def clamping_rhs(t: float, y: np.ndarray) -> np.ndarray:
        clamped = np.maximum(y, 0.0)  # a model clamping a negative, out-of-domain state
        return -2.0 * clamped

    y0 = np.array([[-5.0]])  # starts out-of-domain on purpose
    t_grid = np.linspace(0.0, 1.0, 11)
    result = FixedStepRK4().integrate(clamping_rhs, y0, t_grid)
    assert np.all(np.isfinite(result.y))


def test_rk4_detects_and_refines_a_zero_crossing_event() -> None:
    # A member starting above zero, decaying — event_fn(t, y) = y - 0.5 crosses zero once.
    # Closed form: y(t) = exp(-2t) == 0.5 -> t = ln(2)/2.
    def crosses_half(t: float, y: np.ndarray) -> np.ndarray:
        return y[..., 0] - 0.5

    y0 = np.array([[1.0]])
    t_grid = np.linspace(0.0, 1.0, 51)
    result = FixedStepRK4().integrate(_exponential_decay_rhs, y0, t_grid, event_fns=(crosses_half,))
    assert len(result.events) == 1
    event = result.events[0]
    assert event.event_index == 0
    assert event.member_index == 0
    expected_time = np.log(2.0) / 2.0
    assert event.time == pytest.approx(expected_time, abs=RK4_EVENT_TIME.atol)


def test_rk4_event_refinement_calls_event_fn_with_the_documented_batch_shape() -> None:
    # Code review finding: bisection used to call event_fn with a single already-indexed
    # member (shape (n_state,)), crashing any event_fn written against the documented (N,
    # n_state) -> (N,) contract (§4.2's EventFn), e.g. explicit `y[:, 0]` rather than the
    # shape-agnostic `y[..., 0]` the other test above happens to use.
    def crosses_half(t: float, y: np.ndarray) -> np.ndarray:
        return y[:, 0] - 0.5

    y0 = np.array([[1.0]])
    t_grid = np.linspace(0.0, 1.0, 51)
    result = FixedStepRK4().integrate(_exponential_decay_rhs, y0, t_grid, event_fns=(crosses_half,))
    assert len(result.events) == 1
    expected_time = np.log(2.0) / 2.0
    assert result.events[0].time == pytest.approx(expected_time, abs=RK4_EVENT_TIME.atol)
