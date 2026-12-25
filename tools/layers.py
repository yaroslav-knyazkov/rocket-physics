"""Seam 4 enforcement library (§4.1, §4.2, §4.3, §4.4; RP-002).

`tests/test_layering.py` imports this module and asserts on it; this module owns the layer table
and the AST-walking logic so a rule change is a diff in one place, not a scattered test rewrite.

The layer table maps each top-level module under `src/rocket_physics/` to its architectural layer
(0-5, per §4.1's diagram and §7's directory tree). A module absent from this table is not "layer
0 by default" — `layer_of` raises, which is what keeps the table from silently rotting as new
top-level packages are added.
"""

from __future__ import annotations

import ast
from collections.abc import Iterator
from pathlib import Path

# `errors.py` and `progress.py` are cross-cutting utilities, not part of the layer ladder: usable
# from any layer (§4.4). Modelled as layer -1 so the "downward only" rule (I1-I5) falls out of a
# single numeric comparison instead of a special case: any layer N >= 0 may import a -1 module
# (-1 is never "above" N), and a -1 module may import nothing layered (0 is always "above" -1).
LAYER_OF_MODULE: dict[str, int] = {
    "errors": -1,
    "progress": -1,
    "types": 0,
    "units": 0,
    "constants": 0,
    "config": 0,
    "models": 1,
    "dynamics": 2,
    "numerics": 2,
    "estimation": 2,
    "actuators": 2,
    "control": 2,
    "simulations": 3,
    "optimizations": 3,
    "metrics": 3,
    "api": 4,  # RP-008 creates api.py — Seam 1, the only module a non-core caller may import.
    "loaders": 5,
    "presentation": 5,
}


class UnregisteredModuleError(KeyError):
    """A top-level module exists under `src/rocket_physics/` with no entry in `LAYER_OF_MODULE`."""


def layer_of(module_name: str) -> int:
    """The architectural layer of a top-level module name (e.g. `"types"`, `"models"`).

    Raises `UnregisteredModuleError` rather than defaulting a missing entry to some layer — see
    the module docstring."""
    try:
        return LAYER_OF_MODULE[module_name]
    except KeyError as exc:
        raise UnregisteredModuleError(
            f"{module_name!r} has no entry in tools.layers.LAYER_OF_MODULE — a new top-level "
            "module must be classified there before it can be used."
        ) from exc


def top_level_modules_under(root: Path) -> set[str]:
    """The name of every top-level module directly under `root`: a subpackage (a directory with
    `__init__.py`) or a flat `.py` file, excluding `root`'s own `__init__.py`."""
    names: set[str] = set()
    for entry in root.iterdir():
        if entry.is_dir():
            if (entry / "__init__.py").is_file():
                names.add(entry.name)
        elif entry.suffix == ".py" and entry.stem != "__init__":
            names.add(entry.stem)
    return names


def layer_of_path(path: Path, src_root: Path) -> int | None:
    """The layer of the top-level module that `path` belongs to, given `src_root`
    (`src/rocket_physics/`). Returns `None` for `src_root`'s own `__init__.py`, which is the
    package root, not a top-level module to classify. Raises `UnregisteredModuleError` via
    `layer_of` for anything else not yet in the table."""
    rel = path.relative_to(src_root)
    if len(rel.parts) == 1 and path.name == "__init__.py":
        return None
    top_level_name = rel.parts[0]
    if top_level_name.endswith(".py"):
        top_level_name = top_level_name[: -len(".py")]
    return layer_of(top_level_name)


# §4.2 Seam 4: nothing in L0-L4 reads a file, opens a socket, or imports the one layer (L5) that
# is explicitly allowed to. `rocket_physics.loaders`/`rocket_physics.presentation` cover the
# in-repo L5 sidecars; the rest are the stdlib/third-party doors to the outside world.
BANNED_L0_TO_L4_IMPORTS: tuple[str, ...] = (
    "rocket_physics.loaders",
    "rocket_physics.presentation",
    "matplotlib",
    "requests",
    "urllib",
    "pathlib",
    "os",
    "sys",
)

# Allow-list exceptions (§4.2's rule 2 explicitly permits them, kept empty and commented): a
# module name -> the subset of BANNED_L0_TO_L4_IMPORTS it is permitted to import, with the reason
# recorded right here rather than as a bare noqa in the offending file.
ALLOWED_L0_TO_L4_IMPORT_EXCEPTIONS: dict[str, tuple[str, ...]] = {}


def _with_dotted_prefixes(dotted_name: str) -> set[str]:
    """Every leading prefix of a dotted name: `"a.b.c"` -> `{"a", "a.b", "a.b.c"}`. Needed
    because `import matplotlib.pyplot as plt` must still match a ban on bare `"matplotlib"`
    (code review finding: keeping only the full dotted name let `import os.path` or
    `import matplotlib.pyplot` slip past a ban list of bare top-level names)."""
    parts = dotted_name.split(".")
    return {".".join(parts[: i + 1]) for i in range(len(parts))}


def _imported_full_names(source: str) -> set[str]:
    """Every dotted import target mentioned in `source`, plus every leading prefix of each:
    `import a.b` -> `{"a", "a.b"}`; `from a.b import c` -> `{"a", "a.b", "a.b.c"}`;
    `from a import b` -> `{"a", "a.b"}`."""
    tree = ast.parse(source)
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                names |= _with_dotted_prefixes(alias.name)
        elif isinstance(node, ast.ImportFrom) and node.module is not None:
            names |= _with_dotted_prefixes(node.module)
            for alias in node.names:
                names |= _with_dotted_prefixes(f"{node.module}.{alias.name}")
    return names


def banned_l0_to_l4_imports_in_module(source: str, *, module_name: str | None = None) -> set[str]:
    """Which entries of `BANNED_L0_TO_L4_IMPORTS` `source` imports, minus whatever
    `ALLOWED_L0_TO_L4_IMPORT_EXCEPTIONS` names for `module_name`."""
    hits = _imported_full_names(source) & set(BANNED_L0_TO_L4_IMPORTS)
    allowed = set(ALLOWED_L0_TO_L4_IMPORT_EXCEPTIONS.get(module_name or "", ()))
    return hits - allowed


class _NumpyRandomBindings:
    """How this module's top-level imports bind names that reach `numpy.random`, in each of the
    three shapes Python allows (code review finding: the original detector only covered the
    first of these three)."""

    def __init__(self) -> None:
        # `<name>.random.<fn>()` — `import numpy [as <name>]`.
        self.numpy_module_aliases: set[str] = set()
        # `<name>.<fn>()` — `import numpy.random as <name>` or `from numpy import random as
        # <name>`: `<name>` is bound directly to the `numpy.random` submodule.
        self.random_module_aliases: set[str] = set()
        # `<name>()` — `from numpy.random import <fn> [as <name>]`: `<name>` is bound directly
        # to a specific function, not the module.
        self.bare_function_names: set[str] = set()


def _iter_import_time_nodes(node: ast.AST) -> Iterator[ast.AST]:
    """Every descendant of `node` that executes at import time: everything except the *body*
    of a function/method (which only executes when called). A function's decorators and
    default-argument expressions DO execute at def time (i.e. import time) and are included; a
    class body also executes at class-*definition* time and is included (code review finding:
    an earlier version special-cased only `ClassDef` and treated every other compound statement
    — `if`/`try`/`for`/`while`/`with` — as one opaque leaf, so a function *defined* inside one
    of those was wrongly scanned as if its body ran at import time)."""
    for child in ast.iter_child_nodes(node):
        yield child
        if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef)):
            for decorator in child.decorator_list:
                yield from _iter_import_time_nodes(decorator)
            for default in (*child.args.defaults, *child.args.kw_defaults):
                if default is not None:
                    yield from _iter_import_time_nodes(default)
            continue  # never descend into the function's own body
        yield from _iter_import_time_nodes(child)


def _numpy_random_bindings(tree: ast.Module) -> _NumpyRandomBindings:
    bindings = _NumpyRandomBindings()
    for node in _iter_import_time_nodes(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name == "numpy":
                    bindings.numpy_module_aliases.add(alias.asname or "numpy")
                elif alias.name == "numpy.random":
                    if alias.asname:
                        bindings.random_module_aliases.add(alias.asname)
                    else:
                        # `import numpy.random` (no `as`) binds the name "numpy", not
                        # "numpy.random" — same case as a plain `import numpy`.
                        bindings.numpy_module_aliases.add("numpy")
        elif isinstance(node, ast.ImportFrom) and node.module is not None:
            if node.module == "numpy":
                for alias in node.names:
                    if alias.name == "random":
                        bindings.random_module_aliases.add(alias.asname or alias.name)
            elif node.module == "numpy.random":
                for alias in node.names:
                    bindings.bare_function_names.add(alias.asname or alias.name)
    return bindings


def _logging_module_aliases(tree: ast.Module) -> set[str]:
    """The local name(s) `logging` is bound to — narrows the `basicConfig()` check to the real
    stdlib module (code review finding: matching any `.basicConfig()` call regardless of
    receiver false-positives on an unrelated object with a same-named method)."""
    aliases: set[str] = set()
    for node in _iter_import_time_nodes(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name == "logging":
                    aliases.add(alias.asname or "logging")
    return aliases


def module_level_purity_violations(source: str) -> list[str]:
    """Rule 3 (§4.3 I1/I3): no module-level (import-time-executed) `open(`, `print(`,
    `logging.basicConfig(` or `numpy.random.<fn>(` call — including every binding shape each of
    those can be imported under, and regardless of which compound statement (class body, `if`,
    `try`, `for`, `while`, `with`, ...) it sits inside, as long as that statement itself
    executes at import time (see `_iter_import_time_nodes`). Deliberately narrow: a call made
    inside a *function/method* body is not module-level and is out of scope for this
    AST-checkable rule."""
    tree = ast.parse(source)
    numpy_random = _numpy_random_bindings(tree)
    logging_aliases = _logging_module_aliases(tree)
    violations: list[str] = []
    for node in _iter_import_time_nodes(tree):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if isinstance(func, ast.Name) and func.id == "open":
            violations.append(f"module-level open() at line {node.lineno}")
        elif isinstance(func, ast.Name) and func.id == "print":
            violations.append(f"module-level print() at line {node.lineno}")
        elif (
            isinstance(func, ast.Attribute)
            and func.attr == "basicConfig"
            and isinstance(func.value, ast.Name)
            and func.value.id in logging_aliases
        ):
            violations.append(f"module-level logging.basicConfig() at line {node.lineno}")
        elif isinstance(func, ast.Name) and func.id in numpy_random.bare_function_names:
            violations.append(f"module-level numpy.random.{func.id}() at line {node.lineno}")
        elif (
            isinstance(func, ast.Attribute)
            and isinstance(func.value, ast.Name)
            and func.value.id in numpy_random.random_module_aliases
        ):
            violations.append(f"module-level numpy.random.{func.attr}() at line {node.lineno}")
        elif (
            isinstance(func, ast.Attribute)
            and isinstance(func.value, ast.Attribute)
            and func.value.attr == "random"
            and isinstance(func.value.value, ast.Name)
            and func.value.value.id in numpy_random.numpy_module_aliases
        ):
            violations.append(f"module-level numpy.random.{func.attr}() at line {node.lineno}")
    return violations


def _referenced_rocket_physics_top_level_modules(source: str) -> set[str]:
    """Every top-level `rocket_physics.<X>` package/module referenced by an import in `source`."""
    names: set[str] = set()
    for full_name in _imported_full_names(source):
        prefix = "rocket_physics."
        if full_name.startswith(prefix):
            rest = full_name[len(prefix) :]
            names.add(rest.split(".")[0])
    return names


def downward_import_violations(source: str, *, own_layer: int) -> list[str]:
    """Rule 4 (§4.1, I1-I5): a module at layer `own_layer` must import nothing above it. Raises
    `UnregisteredModuleError` (via `layer_of`) if `source` references a `rocket_physics.<X>` that
    is not yet in the table — the same "fails loudly" guarantee as the table itself."""
    violations: list[str] = []
    for name in sorted(_referenced_rocket_physics_top_level_modules(source)):
        other_layer = layer_of(name)
        if other_layer > own_layer:
            violations.append(
                f"imports rocket_physics.{name} (layer {other_layer}), which is above "
                f"this module's own layer {own_layer}"
            )
    return violations
