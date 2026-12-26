"""The loop as a list of tasks, each with its own clock: a sensor, the filter, a controller.

A task has two numbers that are easy to mix up:

    rate_hz   how OFTEN it starts a computation: at `start_time + k / rate_hz`.
    latency   how LONG a computation takes: the result appears `latency` seconds after its start.

    rate_hz = 10, latency = 0.03:     start     result            start     result
                                      |---------|                 |---------|
                                      t=0.00    t=0.03            t=0.10    t=0.13

A task works on what was known when it STARTED; until its result arrives everyone keeps using the
previous one. A task never computes twice at once: starts that fall while it is still computing
are skipped (there is no queue), and the next start takes the newest data; a `pipelined` task (a
sensor whose output is delayed, such as a GPS) starts on every period and its results arrive in
order, each `latency` after its own start. `latency` is a number
you give, not the real running time, so a flight does not depend on the computer.

All start and result times are known before the flight, so they can be put on the step grid
(`Scheduler.times`) and no integration step contains one.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Any

from rocket_physics.errors import ConfigError

#: Two task times closer than this (s) are the same instant. It equals the grid's `SAME_POINT_S`
#: (`numerics/grid.py`): the step grid merges times that close into one point.
SAME_TASK_TIME_S = 1e-9


@dataclass(frozen=True)
class Task:
    name: str
    rate_hz: float  # starts per second
    run: Callable[[float], Any]  # `run(t)` reads the newest data at its start and returns a result
    publish: Callable[[float, Any], None]  # `publish(t, result)` hands the result over
    latency: float = 0.0  # seconds from a start to its result
    start_time: float = 0.0
    pipelined: bool = False  # a start is not skipped while an earlier one is still in flight


@dataclass(frozen=True)
class _Event:
    time: float
    publishes: bool  # a result arriving; otherwise a start
    task: int  # position in the task list
    start: float  # the start the event belongs to


class Scheduler:
    """Runs the tasks in time order. At equal times, results are published first, then tasks start
    in the order of the list (sensors, then the filter, then the controller)."""

    def __init__(self, tasks: Sequence[Task], t_end: float) -> None:
        for task in tasks:
            if not task.rate_hz > 0.0 or task.latency < 0.0:
                raise ConfigError(f"task {task.name!r}: rate_hz must be > 0 and latency >= 0")
            if not task.start_time >= 0.0:  # also refuses NaN
                raise ConfigError(
                    f"task {task.name!r}: start_time must be >= 0 (a flight starts at 0), "
                    f"got {task.start_time!r}"
                )
        self._tasks = tuple(tasks)
        self._events = sorted(_schedule(self._tasks, t_end), key=_order)
        self._next = 0
        self._results: dict[tuple[int, float], Any] = {}

    @property
    def times(self) -> list[float]:
        """Every start and every result time, for the step grid."""
        return [event.time for event in self._events]

    def advance(self, t: float) -> None:
        """Do everything that happens up to time `t`."""
        while (
            self._next < len(self._events) and self._events[self._next].time <= t + SAME_TASK_TIME_S
        ):
            event = self._events[self._next]
            self._next += 1
            task = self._tasks[event.task]
            if event.publishes:
                task.publish(event.time, self._results.pop((event.task, event.start)))
                continue
            result = task.run(event.time)
            if task.latency == 0.0:
                task.publish(event.time, result)
            else:
                self._results[(event.task, event.start)] = result


def _schedule(tasks: tuple[Task, ...], t_end: float) -> list[_Event]:
    events = []
    for i, task in enumerate(tasks):
        busy_until = -float("inf")
        for k in range(int((t_end - task.start_time) * task.rate_hz + SAME_TASK_TIME_S) + 1):
            start = task.start_time + k / task.rate_hz
            if not task.pipelined and start < busy_until - SAME_TASK_TIME_S:
                continue  # still computing: this start is skipped
            events.append(_Event(start, False, i, start))
            busy_until = start + task.latency
            if task.latency > 0.0 and busy_until <= t_end:
                events.append(_Event(busy_until, True, i, start))
    return events


def _order(event: _Event) -> tuple[int, bool, int]:
    """Time (to a nanosecond), then results before starts, then the task list."""
    return round(event.time / SAME_TASK_TIME_S), not event.publishes, event.task
