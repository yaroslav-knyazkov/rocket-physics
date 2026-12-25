"""`simulations/monte_carlo.py` -- L3: a Monte Carlo study as many ordinary flights.

Each sample draws the dispersed fields of the scenario (`config/dispersion.py`), builds one
concrete scenario from the draw and flies it with `run_flight_from_scenario`, so any number the
scenario holds can vary and nothing is special-cased. The flights may run in a process pool.

Reproducibility: sample `k` has its own random stream, `SeedSequence(seed, spawn_key=(k,))`, so
its draw does not depend on the number of samples or of workers. The scenario of sample `k` also
gets its own `seed`, from that stream. A sample that fails (an invalid
draw, a model error) is recorded with its reason and the others go on.

Only the metrics of each flight are kept, not its trajectory; `sample_scenario` rebuilds the
scenario of any sample to fly it again in full.
"""

from __future__ import annotations

import functools
from collections.abc import Iterable, Iterator
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from typing import Any

import numpy as np
import pydantic

from rocket_physics.config.scenario import Scenario
from rocket_physics.errors import ConfigError, RocketPhysicsError
from rocket_physics.metrics.dispersion import landing_scatter, statistics
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.progress import NullSink, ProgressSink
from rocket_physics.simulations.flight import run_flight_from_scenario
from rocket_physics.simulations.flight_history import flight_history
from rocket_physics.simulations.scenario_models import check_model_parameters
from rocket_physics.types.monte_carlo import FailedSample, MonteCarloResult
from rocket_physics.types.results import SimulationResult

#: What each flight reports, in the order of the result.
METRICS = (
    "apogee_agl",
    "apogee_time",
    "max_speed",
    "max_mach",
    "rail_exit_speed",
    "landing_north",
    "landing_east",
    "landing_range",
    "flight_time",
    "landing_speed",
)

#: The longest reason kept for a failed sample (one console line).
MAX_REASON_CHARS = 100


def sample_scenario(scenario: Scenario, index: int) -> dict[str, Any]:
    """The concrete scenario of sample `index`, as a plain dict ready for `Scenario.validate`."""
    return _draw_sample(scenario, _nominal(scenario), index)[1]


def apogee_event_time(result: SimulationResult) -> float:
    """Time (s, since ignition) of the refined apogee event of a one-member flight; NaN if the
    flight has none. `result.metrics["apogee_time"]` is the highest stored sample instead."""
    return next((event.time for event in result.events.events if event.kind == "apogee"), np.nan)


def run_monte_carlo(
    scenario: Scenario,
    registry: ModelRegistry,
    *,
    samples: int,
    workers: int = 1,
    progress: ProgressSink | None = None,
) -> MonteCarloResult:
    """Fly `samples` dispersed variants of `scenario` (its `dispersion` fields) with `workers`
    processes. Raises `ConfigError` before any flight for a bad dispersion path or option."""
    if samples < 1 or workers < 1:
        raise ConfigError(f"samples and workers must be at least 1, got {samples} and {workers}")
    dispersion = scenario.dispersion
    if not dispersion.fields:
        raise ConfigError("the scenario has no dispersion fields: nothing would vary")
    nominal = _nominal(scenario)
    dispersion.check(nominal)
    if workers > 1:
        _require_builtin_models_only(registry)

    draws, varied = zip(*(_draw_sample(scenario, nominal, k) for k in range(samples)), strict=True)
    sink = progress or NullSink()
    outcomes = []
    for done, outcome in enumerate(_fly_all(varied, registry, workers), start=1):
        outcomes.append(outcome)
        sink.on_step(done / samples, f"sample {done} of {samples}")

    metrics = {name: np.full(samples, np.nan) for name in METRICS}
    failed = []
    for k, (values, reason) in enumerate(outcomes):
        if values is None:
            failed.append(FailedSample(index=k, reason=str(reason)))
            continue
        for name in METRICS:
            metrics[name][k] = values[name]
    return MonteCarloResult(
        samples=samples,
        seed=scenario.seed,
        distributions=dict(dispersion.fields),
        inputs={path: np.array([draw[path] for draw in draws]) for path in dispersion.fields},
        metrics=metrics,
        failed=tuple(failed),
        statistics={name: statistics(values) for name, values in metrics.items()},
        landing=landing_scatter(metrics["landing_north"], metrics["landing_east"]),
    )


def _nominal(scenario: Scenario) -> dict[str, Any]:
    return scenario.model_dump(mode="json", exclude={"dispersion"})


def _draw_sample(
    scenario: Scenario, nominal: dict[str, Any], index: int
) -> tuple[dict[str, float], dict[str, Any]]:
    stream = np.random.SeedSequence(scenario.seed, spawn_key=(index,))
    drawn = scenario.dispersion.draw(np.random.default_rng(stream))
    varied = scenario.dispersion.apply(nominal, drawn)
    # The flight's own seed (sensor noise, later) comes from a child of the stream, so it is
    # different for every sample and does not touch the draws above.
    varied["seed"] = int(stream.spawn(1)[0].generate_state(1)[0])
    return drawn, varied


def _require_builtin_models_only(registry: ModelRegistry) -> None:
    """A worker process starts with the built-in models only: a model added with `register_model`
    exists in this process alone."""
    builtin = ModelRegistry()
    register_builtin_adapters(builtin)
    known = {(info.family, info.name) for info in builtin.list()}
    added = sorted(f"{f}.{n}" for f, n in {(i.family, i.name) for i in registry.list()} - known)
    if added:
        raise ConfigError(
            f"models registered with register_model ({', '.join(added)}) are not visible to "
            "worker processes; run with workers=1"
        )


def _fly_all(
    varied: Iterable[dict[str, Any]], registry: ModelRegistry, workers: int
) -> Iterator[tuple[dict[str, float] | None, str | None]]:
    """The outcome of each flight, in sample order."""
    if workers == 1:
        for config in varied:
            yield _fly_sample(config, registry)
        return
    try:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            yield from pool.map(_fly_sample_in_worker, varied, chunksize=1)
    except BrokenProcessPool as exc:
        raise RocketPhysicsError(
            "a worker process died. Often it ran out of memory: every worker starts its own BLAS "
            "thread pool, so set OPENBLAS_NUM_THREADS=1 and OMP_NUM_THREADS=1 before numpy is "
            "imported, or use fewer workers"
        ) from exc


@functools.cache
def _builtin_registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


def _fly_sample_in_worker(config: dict[str, Any]) -> tuple[dict[str, float] | None, str | None]:
    return _fly_sample(config, _builtin_registry())


def _fly_sample(
    config: dict[str, Any], registry: ModelRegistry
) -> tuple[dict[str, float] | None, str | None]:
    """`(metrics, None)` for a flown sample, `(None, reason)` for one that failed. Any error ends
    the sample, not the study."""
    try:
        scenario = Scenario.model_validate(config)
        check_model_parameters(scenario, registry)
        result = run_flight_from_scenario(scenario, registry)
        return _sample_metrics(scenario, registry, result), None
    except Exception as exc:
        return None, _reason(exc)


def _reason(exc: Exception) -> str:
    """One short line: `path: what is wrong` for each invalid field, else `Type: message`."""
    if isinstance(exc, pydantic.ValidationError):
        text = "; ".join(
            f"{'.'.join(str(part) for part in e['loc']) or 'scenario'}: {e['msg']}"
            for e in exc.errors()
        )
    else:
        text = f"{type(exc).__name__}: {' '.join(str(exc).split())}"
    if len(text) > MAX_REASON_CHARS:
        text = text[: MAX_REASON_CHARS - 3] + "..."
    return text


def _sample_metrics(
    scenario: Scenario, registry: ModelRegistry, result: SimulationResult
) -> dict[str, float]:
    history = flight_history(scenario, registry, result)
    landing = result.landings[0]
    return {
        "apogee_agl": result.apogee_agl[0],
        "apogee_time": apogee_event_time(result),
        "max_speed": float(np.max(history.speed)),
        "max_mach": float(np.max(history.mach)) if np.isfinite(history.mach).any() else np.nan,
        "rail_exit_speed": result.metrics.get("rail_exit_speed", np.nan),
        "landing_north": np.nan if landing is None else landing.north,
        "landing_east": np.nan if landing is None else landing.east,
        "landing_range": np.nan if landing is None else landing.ground_range,
        "flight_time": np.nan if landing is None else landing.time,
        "landing_speed": np.nan if landing is None else landing.speed,
    }
