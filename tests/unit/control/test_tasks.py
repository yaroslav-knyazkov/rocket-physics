"""Tasks with their own rate and latency: when each starts, when its result arrives."""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.control.tasks import Scheduler, Task


class Log:
    """A task that records when it starts and when its result is published."""

    def __init__(self, name: str, rate_hz: float, latency: float = 0.0, start_time: float = 0.0):
        self.starts: list[float] = []
        self.publishes: list[float] = []
        self.task = Task(
            name,
            rate_hz,
            run=self._run,
            publish=lambda t, result: self.publishes.append(t),
            latency=latency,
            start_time=start_time,
        )

    def _run(self, t: float) -> float:
        self.starts.append(t)
        return t


def _run_until(tasks: list[Task], t_end: float, step: float = 0.001) -> None:
    scheduler = Scheduler(tasks, t_end)
    for t in np.arange(0.0, t_end + step / 2, step):
        scheduler.advance(float(t))


def test_start_times_are_exactly_k_over_rate_for_each_rate() -> None:
    fast, slow, third = Log("sensor", 100.0), Log("brake", 10.0), Log("other", 50.0)
    _run_until([fast.task, slow.task, third.task], 1.0)
    for log, rate in ((fast, 100.0), (slow, 10.0), (third, 50.0)):
        assert log.starts == [k / rate for k in range(int(rate) + 1)]


def test_a_result_is_not_published_before_its_latency() -> None:
    log = Log("brake", 10.0, latency=0.03)
    _run_until([log.task], 0.5)
    assert log.publishes == [pytest.approx(s + 0.03) for s in log.starts[:5]]
    assert all(p >= s + 0.03 - 1e-12 for s, p in zip(log.starts, log.publishes, strict=False))


def test_a_task_never_runs_twice_at_once() -> None:
    """Latency of 2.5 periods: the starts that fall while it computes are skipped."""
    log = Log("slow", 1.0, latency=2.5)
    _run_until([log.task], 8.0, step=0.5)
    assert log.starts == [0.0, 3.0, 6.0]
    assert log.publishes == [2.5, 5.5]


def test_the_next_start_may_coincide_with_the_publish_of_the_last() -> None:
    log = Log("exact", 1.0, latency=1.0)
    _run_until([log.task], 3.0, step=0.5)
    assert log.starts == [0.0, 1.0, 2.0, 3.0]


def test_the_scheduler_lists_every_time_the_grid_must_contain() -> None:
    log = Log("brake", 10.0, latency=0.03, start_time=0.2)
    times = Scheduler([log.task], 0.5).times
    for wanted in (0.2, 0.23, 0.3):
        assert np.isclose(times, wanted, atol=1e-12).any()
    assert min(times) == 0.2


def test_at_equal_times_a_publish_comes_before_a_start() -> None:
    order: list[str] = []
    first = Task(
        "late",
        1.0,
        run=lambda t: order.append("late start"),
        publish=lambda t, r: order.append("late publish"),
        latency=1.0,
    )
    second = Task(
        "early", 1.0, run=lambda t: order.append("early start"), publish=lambda t, r: None
    )
    scheduler = Scheduler([first, second], 1.0)
    scheduler.advance(0.0)
    scheduler.advance(1.0)
    assert order == ["late start", "early start", "late publish", "late start", "early start"]


def test_zero_latency_publishes_in_the_same_instant() -> None:
    log = Log("sensor", 10.0)
    _run_until([log.task], 0.3)
    assert log.publishes == log.starts


def test_the_result_does_not_depend_on_real_computing_time() -> None:
    import time

    def slow(t: float) -> float:
        time.sleep(0.005)
        return t

    seen: list[float] = []
    task = Task("slow", 10.0, run=slow, publish=lambda t, r: seen.append(r), latency=0.05)
    _run_until([task], 0.5)
    assert seen == [pytest.approx(k / 10.0) for k in range(len(seen))]
    assert len(seen) == 5


def test_a_pipelined_task_starts_every_period_and_publishes_in_order() -> None:
    """Latency of 2.5 periods: nothing is skipped, each result arrives 2.5 s after its own start."""
    log = Log("gps", 1.0, latency=2.5)
    pipelined = Task(log.task.name, 1.0, log._run, log.task.publish, latency=2.5, pipelined=True)
    _run_until([pipelined], 8.0, step=0.5)
    assert log.starts == [float(k) for k in range(9)]
    assert log.publishes == [k + 2.5 for k in range(6)]
