"""The panels of a Monte Carlo study, each drawn onto an `Axes`."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

import numpy as np

from rocket_physics.presentation.layout import MC_METRICS
from rocket_physics.presentation.plot_style import BLUE, INK, MUTED, ORANGE, note, style, title
from rocket_physics.presentation.quantities import QUANTITIES, header
from rocket_physics.presentation.sensitivity import Sensitivity
from rocket_physics.types.monte_carlo import MonteCarloResult

if TYPE_CHECKING:
    from matplotlib.axes import Axes

# Radius, in standard deviations, of the ellipse that holds 95 % of a 2-D Gaussian scatter.
_RADIUS_95 = math.sqrt(-2.0 * math.log(0.05))
_BINS = 15


def landing_scatter(ax: Axes, study: MonteCarloResult) -> None:
    """Landing points with the 1-sigma and 95 % ellipses of `study.landing`, and the pad."""
    from matplotlib.patches import Ellipse

    style(ax)
    east, north = study.metrics["landing_east"], study.metrics["landing_north"]
    landed = np.isfinite(east) & np.isfinite(north)
    ax.plot(
        east[landed],
        north[landed],
        "o",
        color=BLUE,
        markersize=6,
        markeredgecolor="white",
        label="sample",
        gid="samples",
    )
    if not landed.any():
        note(ax, "no sample landed")
    scatter = study.landing
    if scatter is not None and math.isfinite(scatter.semi_major):
        # the bearing is clockwise from North, the patch angle counterclockwise from East
        angle = 0.0 if math.isnan(scatter.bearing) else 90.0 - scatter.bearing
        for radius, line, text in ((1.0, "-", "1 sigma"), (_RADIUS_95, "--", "95 %")):
            ax.add_patch(
                Ellipse(
                    (scatter.mean_east, scatter.mean_north),
                    2 * radius * scatter.semi_major,
                    2 * radius * scatter.semi_minor,
                    angle=angle,
                    fill=False,
                    edgecolor=INK,
                    linestyle=line,
                    label=text,
                )
            )
    ax.plot(0.0, 0.0, "x", color=ORANGE, markersize=10, markeredgewidth=2.5, label="pad", gid="pad")
    ax.set_aspect("equal", adjustable="datalim")
    ax.margins(0.1)
    ax.legend(loc="best", frameon=False, fontsize=8)
    unit = QUANTITIES["landing_east"][0]
    ax.set_xlabel(header("East", unit))
    ax.set_ylabel(header("North", unit))
    title(ax, f"Landing points, {int(landed.sum())} of {study.samples} flights")


def sensitivity(ax: Axes, drivers: Sensitivity) -> None:
    """A bar per input, the most influential on top: the signed effect of +1 sigma on the metric,
    with the share of the variance written at its end."""
    style(ax)
    ax.grid(False, axis="y")
    rows = range(len(drivers.inputs))
    colors = [BLUE if effect >= 0 else ORANGE for effect in drivers.effect]
    bars = ax.barh(rows, drivers.effect, color=colors, height=0.7)
    ax.bar_label(bars, labels=[f"{s:.1f} %" for s in drivers.share], padding=3, fontsize=8)
    ax.axvline(0.0, color=MUTED, linewidth=0.8)
    ax.set_yticks(rows, drivers.inputs, fontsize=8)
    ax.invert_yaxis()
    ax.margins(x=0.12)
    unit = QUANTITIES.get(drivers.metric, ("-",))[0]
    ax.set_xlabel(header("effect of +1 sigma of the input (label: share of the variance)", unit))
    name = MC_METRICS.get(drivers.metric, (drivers.metric,))[0].split(" [")[0]
    title(ax, f"{name}: sensitivity, linear approximation error {drivers.lae:.1f} %")


def histogram(ax: Axes, study: MonteCarloResult, metric: str, heading: str) -> None:
    """The finite values of one metric, with their median."""
    style(ax)
    values = study.metrics[metric]
    values = values[np.isfinite(values)]
    if values.size:
        ax.hist(values, bins=_BINS, color=BLUE, edgecolor="white", linewidth=1.5)
        median = float(np.median(values))
        unit = QUANTITIES[metric][0]
        ax.axvline(
            median,
            color=INK,
            linestyle="--",
            linewidth=1.2,
            label=f"median {median:.4g} {unit}",
            gid="median",
        )
        ax.margins(y=0.2)
        ax.legend(loc="upper right", frameon=False, fontsize=8)
    else:
        note(ax, "no flight has a value")
    ax.set_xlabel(header(heading.lower(), QUANTITIES[metric][0]))
    ax.set_ylabel("flights")
    title(ax, heading)
