"""Colors, the figure factory and `save_figure`.

matplotlib (the `plots` extra) is imported here only when a figure is made, so the rest of the
package works without it. Figures are built without `pyplot`: nothing is registered globally and
no window opens."""

from __future__ import annotations

import io
from functools import cache
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from matplotlib.axes import Axes
    from matplotlib.figure import Figure

BLUE, ORANGE, AQUA, INK, MUTED, GRID = (
    "#257de0",
    "#f47230",
    "#00b894",
    "#191919",
    "#666666",
    "#e4e4e4",
)
#: Colors of the lines that share a panel, in order.
SERIES = (BLUE, ORANGE, AQUA, "#8a5cd1", "#d1495b", "#b8860b", "#4a5568", "#e377c2")


@cache
def _figure_class() -> type[Figure]:
    try:
        from matplotlib.figure import Figure
    except ImportError as error:
        raise ImportError(
            "plots need matplotlib, which is in the optional `plots` extra: "
            "uv sync --extra plots, or pip install 'rocket-physics[plots]'"
        ) from error

    class NotebookFigure(Figure):
        def _repr_png_(self) -> bytes:  # a notebook shows it without pyplot
            stream = io.BytesIO()
            self.savefig(stream, format="png")
            return stream.getvalue()

    return NotebookFigure


def new_figure(width: float, height: float) -> Figure:
    """An empty figure, `width` by `height` inches."""
    return _figure_class()(figsize=(width, height), dpi=110, layout="constrained")


def style(ax: Axes) -> None:
    ax.set_prop_cycle(color=SERIES)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["left", "bottom"]].set_color(MUTED)
    ax.tick_params(colors=MUTED)


def title(ax: Axes, text: str, pad: float | None = None) -> None:
    ax.set_title(text, loc="left", fontsize=11, color=INK, pad=pad)


def note(ax: Axes, text: str) -> None:
    """A message in the middle of a panel that has nothing to show."""
    ax.text(0.5, 0.5, text, transform=ax.transAxes, ha="center", va="center", color=MUTED)


def save_figure(figure: Figure, path: str | Path, dpi: float = 150) -> Path:
    """Write `figure` to `path` (the suffix picks the format), making the folders."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=dpi)
    return path
