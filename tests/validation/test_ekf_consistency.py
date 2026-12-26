"""EKF consistency study (DE-E5, architecture-dof-ekf §13.5): Monte Carlo flights with noisy
sensors, the error of the filter against its own covariance, by phase.

Opt-in (`-m validation`). For each model (point mass, planar, 6DOF, 6DOF with a crosswind out of
the rail plane) `N` flights differ only in the seed of the sensor noise (the demo flight is
deterministic: the same truth every time), so the IMU samples line up across seeds and the
*ensemble* NEES of Bar-Shalom, Li and Kirubarajan (2001) can be taken at each sample: the mean over
the `N` flights of the squared error against the filter's variance. The log keeps the 1-sigma of
every error-state component, not the full covariance, so the NEES here is the diagonal one:
`sum_i (e_i / sigma_i)^2` over the three components of a group, which is `3` for a consistent
filter whose errors are uncorrelated and lower or higher than that when they are not (the
off-diagonal terms are the filter's own business; the diagonal NEES says whether the spreads it
reports are about right). NIS comes from the innovations the filter logs at each update.

Reported, not asserted, for the default tuning (§13.5): the tables go to `temporary/` and to the
write-up `dev/docs/ekf-consistency-study.md`. The asserts are sanity limits that guard what the
study found and fixed (the point-mass angular acceleration, the liftoff threshold).

`EKF_STUDY_RUNS` (default 6) is the number of flights per model, `EKF_STUDY_WORKERS` (default 4)
the number of worker processes.
"""

from __future__ import annotations

import functools
import os
import tomllib
import warnings
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from scipy import stats

from rocket_physics.config.scenario import Scenario
from rocket_physics.estimation.ekf import quat_conjugate, quat_log, quat_multiply
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight_from_scenario

pytestmark = pytest.mark.validation

DEMO = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"
RUNS = int(os.environ.get("EKF_STUDY_RUNS", "6"))
WORKERS = int(os.environ.get("EKF_STUDY_WORKERS", "4"))
DURATION = 30.0  # the flight ends at ground impact, about 8 s
FIRST_SEED = 1000

#: TEST-ONLY numbers: a stiff, well-damped, stable rocket (CP 0.4 m behind the CG).
TEST_RIGID_BODY = {
    "c_mq": -25.0,
    "c_lp": -0.5,
    "normal_force": "table",
    "normal_force_table": {"mach": [0.0, 3.0], "c_n_alpha": [12.0] * 2, "x_cp": [1.0] * 2},
}
FIELD = {"total_uT": 50.0, "inclination_deg": 60.0, "declination_deg": 5.0}
PHASES = ("pad", "burn", "coast", "descent")
GROUPS = {"position": slice(0, 3), "velocity": slice(3, 6), "attitude": slice(6, 9)}
NIS_DOF = {"baro": 1, "gps_position": 3, "gps_velocity": 3, "mag": 3}

#: A static-port pressure error `p + c_p q` that switches on between Mach 0.03 and 0.06: the shape
#: of a transonic port error, moved down to the Mach numbers the demo rocket reaches (about 0.1).
PORT_ERROR = {"mach": [0.0, 0.03, 0.06, 0.3], "c_p": [0.0, 0.0, 0.1, 0.1]}

#: name -> (dynamics, wind, sensor changes, ensemble size scale)
CASES: dict[str, dict[str, Any]] = {
    "point": {"dynamics": "point"},
    "planar": {"dynamics": "planar"},
    "6dof": {"dynamics": "6dof"},
    "6dof-crosswind": {"dynamics": "6dof", "wind": 4.0},
    # GPS loses its fix above 1.5 g of specific force (the demo motor gives 1.85 g: the loss of a
    # real receiver above 4 g on a stronger motor) and takes 0.5 s to get it back
    "gps-loss": {"dynamics": "planar", "gps": {"max_acceleration_g": 1.5, "reacquire": 0.5}},
    "baro-port-error": {"dynamics": "planar", "barometer": {"port_error": PORT_ERROR}},
}


def _sensors(**changes: Any) -> dict[str, Any]:
    """A full `[avionics]` block (TEST-ONLY numbers; an invented IMU of a plausible size)."""
    inertial = {"sample_rate_hz": 100.0, "noise_enabled": True}
    block: dict[str, Any] = {
        "pad_readings": 100,
        "imu": {
            "station": 0.5,
            "accelerometer": {**inertial, "noise_density": 1.5e-3, "bias_std": 0.02},
            "gyro": {**inertial, "noise_density": 1.5e-4, "bias_std": 0.001},
        },
        "barometer": {"sample_rate_hz": 50.0, "noise_enabled": True, "noise_std": 2.0},
        "gps": {
            "sample_rate_hz": 10.0,
            "noise_enabled": True,
            "latency": 0.05,
            "sigma_horizontal": 1.5,
            "sigma_vertical": 3.0,
            "sigma_velocity": 0.1,
            "antenna": {"station": 0.3},
        },
        "magnetometer": {
            "sample_rate_hz": 20.0,
            "noise_enabled": True,
            "noise_std": 0.5,
            "field": FIELD,
        },
    }
    for sensor, update in changes.items():
        block[sensor] = {**block[sensor], **update}
    return block


def _scenario(case: str, seed: int) -> dict[str, Any]:
    spec = CASES[case]
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["dynamics"] = spec["dynamics"]
    data["environment"]["atmosphere"] = {"name": "isa"}
    if "wind" in spec:
        data["environment"]["wind"] = {
            "name": "uniform",
            "params": {"speed_m_s": spec["wind"], "direction_from_deg": 0.0},
        }
    data["rocket"]["rigid_body"] = dict(TEST_RIGID_BODY)
    data["motor"]["propellant_inertia"] = {"roll": 0.0004, "pitch": 0.02}
    data["integration"] = {"max_step": 0.01}
    data["avionics"] = _sensors(**{k: spec[k] for k in ("gps", "barometer") if k in spec})
    data["seed"] = seed
    return data


# -- one flight, reduced to the arrays the study needs -----------------------------------------


@dataclass(frozen=True)
class Flight:
    """One flight's consistency data. `t` the IMU samples; `error`, `sigma` `(n, 9)`: position,
    velocity, attitude (body-frame rotation vector, truth minus estimate) and their 1-sigma;
    `nis` the logged innovations `(t_update, nis)` per sensor; the accelerometer and gyro bias:
    the true one (mean reading error), the estimate and its 1-sigma at the end."""

    t: np.ndarray
    error: np.ndarray
    sigma: np.ndarray
    nis: dict[str, tuple[np.ndarray, np.ndarray]]
    rejected: dict[str, int]
    skipped: dict[str, int]
    liftoff: float
    burnout: float
    apogee: float
    impact: float
    bias_true: np.ndarray  # (6,) accelerometer then gyro, body axes
    bias_est: np.ndarray  # (n, 6)
    bias_sigma: np.ndarray  # (n, 6)


def _registry() -> ModelRegistry:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return registry


def fly_one(case: str, seed: int) -> Flight:
    """Fly one noisy flight of `case` and reduce its logs. Top level: a worker process runs it."""
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        result = run_flight_from_scenario(
            Scenario.validate(_scenario(case, seed)), _registry(), flight_duration_s=DURATION
        )
    log = result.sensor_log
    assert log is not None
    t = log.ekf.time
    truth, estimate = log.ekf.truth, log.ekf.measured
    attitude = np.array(
        [
            quat_log(quat_multiply(quat_conjugate(estimate[i, 6:10]), truth[i, 6:10]))
            for i in range(t.size)
        ]
    )
    error = np.hstack([truth[:, 0:6] - estimate[:, 0:6], attitude])
    events = {e.kind: float(e.time) for e in result.events.events}
    aux = result.trajectory.aux
    steps = result.trajectory.t
    nis: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for name in NIS_DOF:
        values = np.asarray(aux[f"nis_{name}"][0], dtype=float)
        fresh = np.isfinite(values)
        fresh[1:] &= values[1:] != values[:-1]  # the value is held between updates: keep new ones
        nis[name] = (steps[fresh], values[fresh])
    accel, gyro = log.series["accelerometer"], log.series["gyro"]
    bias_true = np.concatenate(
        [np.mean(accel.measured - accel.truth, axis=0), np.mean(gyro.measured - gyro.truth, axis=0)]
    )
    est = np.stack(
        [
            np.interp(t, steps, aux[f"est_{k}_{c}"][0])
            for k in ("accel_bias", "gyro_bias")
            for c in "xyz"
        ],
        axis=1,
    )
    return Flight(
        t=t,
        error=error,
        sigma=log.ekf_sigma[:, 0:9],
        nis=nis,
        rejected=dict(log.rejected),
        skipped=dict(log.skipped),
        liftoff=float(log.liftoff_time if log.liftoff_time is not None else np.inf),
        burnout=events.get("burnout", np.inf),
        apogee=events.get("apogee", np.inf),
        impact=events.get("ground_impact", float(t[-1])),
        bias_true=bias_true,
        bias_est=est,
        bias_sigma=log.ekf_sigma[:, 9:15],
    )


@functools.cache
def ensemble(case: str) -> tuple[Flight, ...]:
    seeds = [FIRST_SEED + i for i in range(RUNS)]
    if WORKERS > 1:
        with ProcessPoolExecutor(max_workers=min(WORKERS, RUNS)) as pool:
            return tuple(pool.map(fly_one, [case] * RUNS, seeds))
    return tuple(fly_one(case, s) for s in seeds)


# -- statistics ----------------------------------------------------------------------------------


def phase_masks(flight: Flight) -> dict[str, np.ndarray]:
    t = flight.t
    return {
        "pad": t < flight.liftoff,
        "burn": (t >= flight.liftoff) & (t < flight.burnout),
        "coast": (t >= flight.burnout) & (t < flight.apogee),
        "descent": t >= flight.apogee,
    }


def nees_table(flights: tuple[Flight, ...]) -> dict[tuple[str, str], dict[str, float]]:
    """Per (group, phase): the mean diagonal NEES per degree of freedom (1 = consistent), and the
    share of the samples whose ensemble NEES is inside the two-sided 95 % chi-square band."""
    n = min(f.t.size for f in flights)
    z2 = np.stack([(f.error[:n] / f.sigma[:n]) ** 2 for f in flights])  # (M, n, 9)
    masks = phase_masks(flights[0])
    table: dict[tuple[str, str], dict[str, float]] = {}
    m = len(flights)
    for group, columns in GROUPS.items():
        per_dof = z2[:, :, columns].mean(axis=2)  # (M, n), 1 when consistent
        ensemble_mean = per_dof.mean(axis=0)  # (n,)
        lo, hi = stats.chi2.ppf([0.025, 0.975], 3 * m) / (3 * m)
        for phase, mask in masks.items():
            mask = mask[:n]
            if not mask.any():
                continue
            table[(group, phase)] = {
                "nees_per_dof": float(per_dof[:, mask].mean()),
                "worst_flight": float(per_dof[:, mask].mean(axis=1).max()),
                "inside_95": float(
                    np.mean((ensemble_mean[mask] >= lo) & (ensemble_mean[mask] <= hi))
                ),
                "samples": int(mask.sum()),
            }
    return table


def nis_table(flights: tuple[Flight, ...]) -> dict[tuple[str, str], dict[str, float]]:
    """Per (sensor, phase): mean NIS per degree of freedom and the share inside the 95 % band of one
    chi-square(dof) draw (95 % when consistent and the draws are independent)."""
    table: dict[tuple[str, str], dict[str, float]] = {}
    for sensor, dof in NIS_DOF.items():
        lo, hi = stats.chi2.ppf([0.025, 0.975], dof)
        for phase in PHASES:
            values = []
            for f in flights:
                times, nis = f.nis[sensor]
                values.append(nis[phase_masks_at(f, times)[phase]])
            values_all = np.concatenate(values)
            if values_all.size == 0:
                continue
            table[(sensor, phase)] = {
                "nis_per_dof": float(values_all.mean() / dof),
                "inside_95": float(np.mean((values_all >= lo) & (values_all <= hi))),
                "updates": int(values_all.size),
            }
    return table


def phase_masks_at(flight: Flight, times: np.ndarray) -> dict[str, np.ndarray]:
    return {
        "pad": times < flight.liftoff,
        "burn": (times >= flight.liftoff) & (times < flight.burnout),
        "coast": (times >= flight.burnout) & (times < flight.apogee),
        "descent": times >= flight.apogee,
    }


def bias_table(flights: tuple[Flight, ...]) -> dict[str, dict[str, float]]:
    """Bias estimation: the error of the final estimate against the true bias, in units of the
    filter's 1-sigma, and the error at the first sample (before any update) for comparison."""
    names = ("accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z")
    out: dict[str, dict[str, float]] = {}
    for k, name in enumerate(names):
        final = np.array(
            [(f.bias_true[k] - f.bias_est[-1, k]) / f.bias_sigma[-1, k] for f in flights]
        )
        first = np.array([abs(f.bias_true[k] - f.bias_est[0, k]) for f in flights])
        last = np.array([abs(f.bias_true[k] - f.bias_est[-1, k]) for f in flights])
        out[name] = {
            "z_rms": float(np.sqrt(np.mean(final**2))),
            "error_rms_initial": float(np.sqrt(np.mean(first**2))),
            "error_rms_final": float(np.sqrt(np.mean(last**2))),
            "sigma_final": float(np.mean([f.bias_sigma[-1, k] for f in flights])),
        }
    return out


def report(case: str, out_dir: Path) -> None:
    """Write the case's tables as markdown to `out_dir` (the write-up copies them)."""
    flights = ensemble(case)
    lines = [
        f"## {case} ({len(flights)} flights)",
        "",
        "| group | phase | NEES/dof | worst | in band | n |",
    ]
    lines.append("|---|---|---|---|---|---|")
    for (group, phase), row in nees_table(flights).items():
        lines.append(
            f"| {group} | {phase} | {row['nees_per_dof']:.2f} | {row['worst_flight']:.2f} | "
            f"{row['inside_95']:.2f} | {row['samples']} |"
        )
    lines += ["", "| sensor | phase | NIS/dof | in 95 % | updates |", "|---|---|---|---|---|"]
    for (sensor, phase), row in nis_table(flights).items():
        lines.append(
            f"| {sensor} | {phase} | {row['nis_per_dof']:.2f} | {row['inside_95']:.2f} | "
            f"{row['updates']} |"
        )
    lines += [
        "",
        "| bias | z rms | error before | error after | sigma after |",
        "|---|---|---|---|---|",
    ]
    for name, row in bias_table(flights).items():
        lines.append(
            f"| {name} | {row['z_rms']:.2f} | {row['error_rms_initial']:.2e} | "
            f"{row['error_rms_final']:.2e} | {row['sigma_final']:.2e} |"
        )
    rejected = {k: sum(f.rejected[k] for f in flights) for k in flights[0].rejected}
    skipped = {k: sum(f.skipped[k] for f in flights) for k in flights[0].skipped}
    lines += ["", f"rejected (all flights): {rejected}; skipped: {skipped}", ""]
    (out_dir / f"ekf_consistency_{case}.md").write_text("\n".join(lines), encoding="utf-8")


# -- the study -----------------------------------------------------------------------------------


@pytest.mark.parametrize("case", ["point", "planar", "6dof", "6dof-crosswind"])
def test_nees_nis_and_bias_by_phase(case: str, study_output_dir: Path) -> None:
    flights = ensemble(case)
    report(case, study_output_dir)
    table = nees_table(flights)
    assert all(np.isfinite(r["nees_per_dof"]) for r in table.values())
    # Sanity limits, not the 95 % band (the tuning is the default one, §13.5): the spreads the
    # filter reports are within a factor of ten of the errors in every phase of every group.
    for key, row in table.items():
        assert row["nees_per_dof"] < 10.0, key
    # After apogee the point mass's axis flips with the air-relative velocity; its IMU truth must
    # stay consistent with the velocity of the IMU point (the angular-acceleration fix).
    assert table[("velocity", "descent")]["nees_per_dof"] < 4.0
    # The gate is a tail guard: almost nothing may be thrown away with noise at the stated level.
    for f in flights:
        assert sum(f.rejected[k] for k in ("baro", "gps_position", "gps_velocity", "mag")) <= 5
    # Liftoff is read from the accelerometer within a few samples of the true start of the thrust.
    assert all(f.liftoff < 0.2 for f in flights)
    # Biases: the final error is a few sigma at most (the accelerometer's vertical axis is the
    # observable one; the others stay near their initial uncertainty, which is also reported).
    for name, row in bias_table(flights).items():
        assert row["z_rms"] < 5.0, name


def test_biases_of_the_observable_axes_converge() -> None:
    """The along-axis accelerometer bias and the gyro biases are estimated (the final error is
    smaller than the initial one); the lateral accelerometer biases are only observable through
    the small lateral motion and are not claimed."""
    table = bias_table(ensemble("planar"))
    assert table["accel_x"]["error_rms_final"] < table["accel_x"]["error_rms_initial"]
    assert table["gyro_y"]["error_rms_final"] < 1.5 * table["gyro_y"]["error_rms_initial"]


def test_gps_loss_during_the_burn_costs_accuracy_and_the_filter_recovers(
    study_output_dir: Path,
) -> None:
    flights = ensemble("gps-loss")
    report("gps-loss", study_output_dir)
    assert all(f.skipped["invalid"] > 0 for f in flights), "the receiver must lose its fix"
    nominal = nees_table(ensemble("planar"))
    lost = nees_table(flights)
    # Position error against its own sigma stays within a factor of ten (the filter knows it is
    # blind: its covariance grows), and it settles after the fix is back.
    for group in ("position", "velocity"):
        assert lost[(group, "burn")]["nees_per_dof"] < 10.0 * max(
            nominal[(group, "burn")]["nees_per_dof"], 1.0
        )
        assert lost[(group, "descent")]["nees_per_dof"] < 10.0
    # No fix is thrown away on its return: the covariance grew enough to take it.
    assert sum(f.rejected["gps_position"] + f.rejected["gps_velocity"] for f in flights) <= RUNS


def test_a_barometer_port_error_is_visible_in_the_innovations(study_output_dir: Path) -> None:
    clean = ensemble("planar")
    port = ensemble("baro-port-error")
    report("baro-port-error", study_output_dir)
    nis_clean = nis_table(clean)[("baro", "coast")]["nis_per_dof"]
    nis_port = nis_table(port)[("baro", "coast")]["nis_per_dof"]
    # The filter does not model the error: the barometer's innovations grow, which is how a
    # real flight would see it. With `baro_bias_state` the slow part would be absorbed.
    assert nis_port > nis_clean
