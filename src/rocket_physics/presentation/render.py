"""`presentation/render.py` -- draws the sections of `layout.py` as text, and reads their data.

`SectionInfo` is the base of `FlightInfo` and `MonteCarloInfo`: `info_all()` prints every section,
`data_all()` returns the same numbers as plain data.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from rocket_physics.presentation.layout import Section, Table

LABEL_WIDTH = 36
VALUE_WIDTH = 12


class SectionInfo:
    """Subclasses name their `sections`; each `info_<name>` / `data_<name>` method of a subclass
    is one call of `_print(name)` / `_data(name)`."""

    sections: tuple[Section, ...] = ()

    def _section(self, name: str) -> Section:
        return next(section for section in self.sections if section.name == name)

    def _print(self, name: str) -> None:
        print(render_section(self._section(name), self))

    def _data(self, name: str) -> dict[str, Any]:
        return section_data(self._section(name), self)

    def info_all(self) -> None:
        """Print every section."""
        for section in self.sections:
            self._print(section.name)

    def data_all(self) -> dict[str, dict[str, Any]]:
        """The data of every section, by section name."""
        return {section.name: self._data(section.name) for section in self.sections}


def section_data(section: Section, info: Any) -> dict[str, Any]:
    """`{row key: value}` and, for a table, `"table": [{"label": ..., column key: value}, ...]`."""
    data = {row.key: _plain(row.get(info)) for row in section.rows}
    if section.table is not None:
        data["table"] = [
            {"label": line.label}
            | {column.key: _plain(column.get(info, line.item)) for column in section.table.columns}
            for line in section.table.lines(info)
        ]
    return data


def render_section(section: Section, info: Any) -> str:
    out = ["", section.title, "-" * len(section.title)]
    for row in section.rows:
        value = _text(row.get(info), row.fmt)
        out.append(f"  {row.label:<{LABEL_WIDTH}}{value:>{VALUE_WIDTH}} {row.unit}".rstrip())
    if section.table is not None:
        out += _render_table(section.table, info)
    return "\n".join(out)


def _render_table(table: Table, info: Any) -> list[str]:
    lines = table.lines(info)
    if not lines:
        return ["  (none)"]
    cells = [
        [
            _text(
                column.get(info, line.item),
                line.fmt if column.per_line and line.fmt else column.fmt,
            )
            for column in table.columns
        ]
        for line in lines
    ]
    first = max(len(line.label) for line in lines)
    widths = [
        max(
            len(column.label),
            len(column.unit) + 2 if column.unit else 0,
            *(len(c[i]) for c in cells),
        )
        for i, column in enumerate(table.columns)
    ]
    header = [f"  {'':<{first}}"] + [f"  {c.label:>{w}}" for c, w in zip(table.columns, widths)]
    units = [f"  {'':<{first}}"] + [
        f"  {('[' + c.unit + ']' if c.unit else ''):>{w}}" for c, w in zip(table.columns, widths)
    ]
    body = [
        "".join([f"  {line.label:<{first}}"] + [f"  {cell:>{w}}" for cell, w in zip(row, widths)])
        for line, row in zip(lines, cells)
    ]
    return ["".join(header).rstrip(), *([u] if (u := "".join(units).rstrip()) else []), *body]


def _text(value: Any, fmt: str) -> str:
    """The printed form of a value; `n/a` when there is none."""
    if value is None or (isinstance(value, float | np.floating) and math.isnan(value)):
        return "n/a"
    text = format(value, fmt)
    if text.startswith("-") and set(text[1:]) <= set("0."):  # a small negative rounds to "-0.0"
        text = text[1:]
    return text


def _plain(value: Any) -> Any:
    """A numpy number as a Python one, so the data prints and serialises cleanly."""
    return value.item() if isinstance(value, np.generic) else value
