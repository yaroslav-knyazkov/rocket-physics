"""Seam 4 (layering/purity) and C5 (no shell) enforcement — written in ticket 1 (RP-001), not
later (§7, §4.2, §4.4).

RP-001 lands the subset of Seam 4 that C5 and the I6 refinement need right now: no CLI framework,
no `__main__`, no console entry point, no project-specific names in `src/`. The full AST-walk over
every L0-L4 import rule (I1-I5) is RP-002's scope and will likely promote the helpers below into
`tools/layers.py`.
"""

from __future__ import annotations

import ast
import tomllib
from pathlib import Path

import pytest
from layers import (
    LAYER_OF_MODULE,
    UnregisteredModuleError,
    _imported_full_names,
    banned_l0_to_l4_imports_in_module,
    downward_import_violations,
    layer_of,
    layer_of_path,
    module_level_purity_violations,
    top_level_modules_under,
)

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_ROOT = REPO_ROOT / "src" / "rocket_physics"

# I6 refinement (§4.3): no module under src/ may be named after or mention a project. fx27 is the
# live example; cspace/euroc are its two campaigns (§13), named in the same architecture section.
BANNED_PROJECT_TOKENS = ("fx27", "cspace", "euroc")

BANNED_CLI_IMPORTS = ("argparse", "click", "typer")


def _iter_py_files(root: Path) -> list[Path]:
    return sorted(root.rglob("*.py"))


def _imported_module_names(source: str) -> set[str]:
    """Top-level module name of every `import x` / `from x import y` in `source`."""
    tree = ast.parse(source)
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                names.add(alias.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom) and node.module is not None:
            names.add(node.module.split(".")[0])
    return names


def _banned_imports_in_file(path: Path, banned: tuple[str, ...]) -> set[str]:
    return _imported_module_names(path.read_text(encoding="utf-8")) & set(banned)


def _tokens_mentioned_in_file(path: Path, tokens: tuple[str, ...]) -> set[str]:
    haystack = path.read_text(encoding="utf-8").lower()
    name_haystack = path.name.lower()
    return {
        token for token in tokens if token.lower() in haystack or token.lower() in name_haystack
    }


# -- detector unit tests (synthetic fixtures; independent of the real src/ tree) ----------------


def test_banned_import_detector_flags_a_cli_framework_import(tmp_path: Path) -> None:
    module = tmp_path / "offender.py"
    module.write_text("import argparse\n", encoding="utf-8")
    assert _banned_imports_in_file(module, BANNED_CLI_IMPORTS) == {"argparse"}


def test_banned_import_detector_flags_a_from_import(tmp_path: Path) -> None:
    module = tmp_path / "offender.py"
    module.write_text("from click import command\n", encoding="utf-8")
    assert _banned_imports_in_file(module, BANNED_CLI_IMPORTS) == {"click"}


def test_banned_import_detector_allows_a_clean_module(tmp_path: Path) -> None:
    module = tmp_path / "clean.py"
    module.write_text("import numpy as np\n\n\ndef f(x):\n    return np.sin(x)\n", encoding="utf-8")
    assert _banned_imports_in_file(module, BANNED_CLI_IMPORTS) == set()


def test_project_token_detector_flags_a_mention_in_a_comment(tmp_path: Path) -> None:
    module = tmp_path / "offender.py"
    module.write_text("# tuned for the fx27 campaign\nX = 1\n", encoding="utf-8")
    assert _tokens_mentioned_in_file(module, BANNED_PROJECT_TOKENS) == {"fx27"}


def test_project_token_detector_flags_a_mention_in_a_filename(tmp_path: Path) -> None:
    module = tmp_path / "cspace_motor.py"
    module.write_text("X = 1\n", encoding="utf-8")
    assert _tokens_mentioned_in_file(module, BANNED_PROJECT_TOKENS) == {"cspace"}


def test_project_token_detector_allows_a_clean_module(tmp_path: Path) -> None:
    module = tmp_path / "clean.py"
    module.write_text("X = 1\n", encoding="utf-8")
    assert _tokens_mentioned_in_file(module, BANNED_PROJECT_TOKENS) == set()


# -- real-tree guards (always green by construction; they fail the moment someone regresses) ----


def test_no_cli_framework_imports_under_src() -> None:
    violations = {
        str(path.relative_to(REPO_ROOT)): hit
        for path in _iter_py_files(SRC_ROOT)
        if (hit := _banned_imports_in_file(path, BANNED_CLI_IMPORTS))
    }
    assert violations == {}


def test_no_dunder_main_under_src() -> None:
    offenders = [str(p.relative_to(REPO_ROOT)) for p in SRC_ROOT.rglob("__main__.py")]
    assert offenders == []


def test_no_project_specific_names_under_src() -> None:
    violations = {
        str(path.relative_to(REPO_ROOT)): hit
        for path in _iter_py_files(SRC_ROOT)
        if (hit := _tokens_mentioned_in_file(path, BANNED_PROJECT_TOKENS))
    }
    assert violations == {}


def test_relative_imports_are_banned_by_ruff_not_by_this_file() -> None:
    # Code review finding: `_imported_full_names`-based detection cannot safely resolve
    # `from ..presentation import plots` to an absolute `rocket_physics.presentation` without
    # knowing the importing module's own dotted path — and getting that resolution wrong would
    # be worse than not attempting it. Confirmed instead: ruff's flake8-tidy-imports rule
    # (TID252, "prefer absolute imports") is enabled in this repo's lint config, so any relative
    # import that crosses a package boundary — exactly the shape that could hide a layering
    # violation — is already caught by `ruff check`, a sibling gate to this test suite, before
    # rule 2/4's absolute-import assumption is ever reached.
    data = tomllib.loads((REPO_ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    selected_rules = data.get("tool", {}).get("ruff", {}).get("lint", {}).get("select", [])
    assert "TID" in selected_rules


def test_no_console_scripts_in_pyproject() -> None:
    data = tomllib.loads((REPO_ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    project = data.get("project", {})
    assert "scripts" not in project
    assert "gui-scripts" not in project
    entry_points = project.get("entry-points", {})
    assert "console_scripts" not in entry_points


# -- RP-002: the layer table (§4.1, §4.2) ---------------------------------------------------------


def test_layer_of_a_known_module_returns_its_documented_layer() -> None:
    assert layer_of("types") == 0
    assert layer_of("models") == 1
    assert layer_of("numerics") == 2
    assert layer_of("simulations") == 3
    assert layer_of("loaders") == 5


def test_layer_of_an_unregistered_module_fails_loudly() -> None:
    # "A new top-level package with no entry fails loudly — this is what keeps the table from
    # rotting." A silent default (e.g. returning None or 0) would let a real omission pass.
    with pytest.raises(UnregisteredModuleError):
        layer_of("not_a_real_module")


def test_errors_and_progress_are_cross_cutting_not_part_of_the_layer_ladder() -> None:
    # Usable from any layer (§4.4); modelled as layer -1 so the "downward only" rule (I1-I5)
    # falls out of the same numeric comparison: anything may import them (-1 is never "above"
    # any layer), and they may import nothing layered (0 and up is always "above" -1).
    assert layer_of("errors") == -1
    assert layer_of("progress") == -1


def test_top_level_modules_under_finds_both_packages_and_flat_modules(tmp_path: Path) -> None:
    (tmp_path / "pkg_a").mkdir()
    (tmp_path / "pkg_a" / "__init__.py").write_text("", encoding="utf-8")
    (tmp_path / "flat_module.py").write_text("", encoding="utf-8")
    (tmp_path / "__init__.py").write_text("", encoding="utf-8")  # the package root itself
    (tmp_path / "py.typed").write_text("", encoding="utf-8")  # not a module
    found = top_level_modules_under(tmp_path)
    assert found == {"pkg_a", "flat_module"}


def test_every_top_level_module_actually_under_src_is_registered_in_the_table() -> None:
    unregistered = sorted(top_level_modules_under(SRC_ROOT) - set(LAYER_OF_MODULE))
    assert unregistered == []


def test_layer_of_path_resolves_a_flat_top_level_module(tmp_path: Path) -> None:
    (tmp_path / "errors.py").write_text("", encoding="utf-8")
    assert layer_of_path(tmp_path / "errors.py", tmp_path) == -1


def test_layer_of_path_resolves_a_file_nested_inside_a_subpackage(tmp_path: Path) -> None:
    (tmp_path / "models" / "atmosphere").mkdir(parents=True)
    f = tmp_path / "models" / "atmosphere" / "isa.py"
    f.write_text("", encoding="utf-8")
    assert layer_of_path(f, tmp_path) == 1


def test_layer_of_path_has_no_opinion_on_the_package_roots_own_init(tmp_path: Path) -> None:
    # src/rocket_physics/__init__.py itself is not a "top-level module" to classify.
    f = tmp_path / "__init__.py"
    f.write_text("", encoding="utf-8")
    assert layer_of_path(f, tmp_path) is None


# -- RP-002 rule 2: flat banned imports for L0-L4 (§4.2 Seam 4) -----------------------------------


def test_banned_l0_to_l4_import_detector_flags_pathlib(tmp_path: Path) -> None:
    module = tmp_path / "offender.py"
    module.write_text("import pathlib\n", encoding="utf-8")
    assert banned_l0_to_l4_imports_in_module(module.read_text(encoding="utf-8")) == {"pathlib"}


def test_banned_l0_to_l4_import_detector_flags_loaders_via_from_import(tmp_path: Path) -> None:
    module = tmp_path / "offender.py"
    module.write_text("from rocket_physics import loaders\n", encoding="utf-8")
    assert banned_l0_to_l4_imports_in_module(module.read_text(encoding="utf-8")) == {
        "rocket_physics.loaders"
    }


def test_banned_l0_to_l4_import_detector_flags_a_dotted_submodule_import(tmp_path: Path) -> None:
    # Code review finding: `import matplotlib.pyplot as plt` kept the full dotted name verbatim
    # ("matplotlib.pyplot"), which never matched the bare "matplotlib" ban entry.
    module = tmp_path / "offender.py"
    module.write_text("import matplotlib.pyplot as plt\n", encoding="utf-8")
    assert "matplotlib" in banned_l0_to_l4_imports_in_module(module.read_text(encoding="utf-8"))


def test_banned_l0_to_l4_import_detector_flags_a_dotted_stdlib_import(tmp_path: Path) -> None:
    module = tmp_path / "offender.py"
    module.write_text("import os.path\n", encoding="utf-8")
    assert "os" in banned_l0_to_l4_imports_in_module(module.read_text(encoding="utf-8"))


def test_banned_l0_to_l4_import_detector_allows_a_clean_module(tmp_path: Path) -> None:
    module = tmp_path / "clean.py"
    module.write_text("import numpy as np\n", encoding="utf-8")
    assert banned_l0_to_l4_imports_in_module(module.read_text(encoding="utf-8")) == set()


def test_no_l0_to_l4_module_under_src_has_a_banned_import() -> None:
    violations = {
        str(path.relative_to(REPO_ROOT)): hit
        for path in _iter_py_files(SRC_ROOT)
        if layer_of_path(path, SRC_ROOT) != 5
        and (hit := banned_l0_to_l4_imports_in_module(path.read_text(encoding="utf-8")))
    }
    assert violations == {}


# -- RP-002 rule 3: module-level purity (open/print/logging.basicConfig/np.random, §4.3 I1/I3) ---


def test_module_level_purity_detector_flags_a_top_level_open_call() -> None:
    source = "f = open('x.txt')\n"
    assert any("open" in v for v in module_level_purity_violations(source))


def test_module_level_purity_detector_flags_a_top_level_print_call() -> None:
    source = "print('hello')\n"
    assert any("print" in v for v in module_level_purity_violations(source))


def test_module_level_purity_detector_flags_logging_basicconfig() -> None:
    source = "import logging\nlogging.basicConfig()\n"
    assert any("basicConfig" in v for v in module_level_purity_violations(source))


def test_module_level_purity_detector_flags_module_level_numpy_random() -> None:
    source = "import numpy as np\nRNG = np.random.default_rng()\n"
    assert any("random" in v for v in module_level_purity_violations(source))


def test_module_level_purity_detector_flags_from_numpy_random_import(tmp_path: Path) -> None:
    # Code review finding: the detector only matched the `<alias>.random.<fn>()` attribute
    # chain, so `from numpy.random import default_rng; RNG = default_rng()` — the exact
    # module-level-RNG violation I3 bans — slipped past as a bare Name call.
    source = "from numpy.random import default_rng\nRNG = default_rng()\n"
    assert any("random" in v for v in module_level_purity_violations(source))


def test_module_level_purity_detector_flags_numpy_random_import_with_alias() -> None:
    source = "import numpy.random as npr\nRNG = npr.default_rng()\n"
    assert any("random" in v for v in module_level_purity_violations(source))


def test_module_level_purity_detector_flags_from_numpy_import_random_as_alias() -> None:
    source = "from numpy import random as nr\nRNG = nr.default_rng()\n"
    assert any("random" in v for v in module_level_purity_violations(source))


def test_module_level_purity_detector_does_not_false_positive_on_a_function_inside_an_if() -> None:
    # Code review finding: a module-level `if`/`try`/`for`/`while` block was treated as one
    # opaque leaf and ast.walk'd whole, so a function *defined* inside such a block (its body
    # never executing at import time) was wrongly scanned as import-time code.
    source = "if True:\n    def load():\n        return open('f.txt')\n"
    assert module_level_purity_violations(source) == []


def test_module_level_purity_detector_flags_a_call_inside_an_if_tests_own_condition() -> None:
    # The `if`'s own test expression DOES execute at import time.
    source = "if open('f.txt'):\n    X = 1\n"
    assert any("open" in v for v in module_level_purity_violations(source))


def test_module_level_purity_detector_flags_from_numpy_random_import_inside_try() -> None:
    # Code review finding: the binding scanners only looked at tree.body directly, so an
    # import guarded by a module-level try/except (a common optional-dependency pattern) was
    # never registered, and the real I3 violation that followed it went undetected.
    source = (
        "try:\n"
        "    from numpy.random import default_rng\n"
        "except ImportError:\n"
        "    default_rng = None\n"
        "\n"
        "RNG = default_rng()\n"
    )
    assert any("random" in v for v in module_level_purity_violations(source))


def test_module_level_purity_detector_flags_a_call_inside_a_class_body() -> None:
    # Code review finding: a class body executes at class-*definition* time (i.e. at import
    # time), unlike a function body — it must not be skipped the same way a function is.
    source = "class Defaults:\n    LOG = open('f.txt')\n"
    assert any("open" in v for v in module_level_purity_violations(source))


def test_module_level_purity_detector_allows_the_call_inside_a_method() -> None:
    # A method defined inside that same class body is only called later — still out of scope.
    source = "class Defaults:\n    def load(self):\n        return open('f.txt')\n"
    assert module_level_purity_violations(source) == []


def test_module_level_purity_detector_does_not_false_positive_on_an_unrelated_basicconfig() -> None:
    # Code review finding: matching any `.basicConfig()` call regardless of receiver
    # false-positives on an unrelated object with a same-named method.
    source = "app_config = object()\napp_config.basicConfig()\n"
    assert module_level_purity_violations(source) == []


def test_module_level_purity_detector_allows_the_same_calls_inside_a_function() -> None:
    # The ban is specifically module-level (import-time) purity — a function that takes an
    # explicit `numpy.random.Generator` and is only ever called by a caller is fine (I3); this
    # detector's narrow AST-checkable job is catching *global* state created at import time.
    source = (
        "import numpy as np\n"
        "\n"
        "def f(rng: np.random.Generator) -> float:\n"
        "    print('debug')\n"
        "    return rng.normal()\n"
    )
    assert module_level_purity_violations(source) == []


def test_module_level_purity_detector_allows_a_clean_module() -> None:
    assert module_level_purity_violations("import numpy as np\n\n\nX = 1\n") == []


def test_no_l0_to_l4_module_under_src_has_a_module_level_purity_violation() -> None:
    violations = {
        str(path.relative_to(REPO_ROOT)): hits
        for path in _iter_py_files(SRC_ROOT)
        if layer_of_path(path, SRC_ROOT) != 5
        and (hits := module_level_purity_violations(path.read_text(encoding="utf-8")))
    }
    assert violations == {}


# -- RP-002 rule 4: import direction is downward only (§4.1, §4.3 I1-I5) -------------------------


def test_downward_import_detector_allows_a_higher_layer_importing_a_lower_one() -> None:
    # simulations/ (L3) importing types/ (L0) is the whole point of the layer ladder.
    source = "from rocket_physics.types import state\n"
    assert downward_import_violations(source, own_layer=3) == []


def test_downward_import_detector_flags_a_lower_layer_importing_a_higher_one() -> None:
    # dynamics/ (L2) importing simulations/ (L3) would be the layering violation Seam 4 exists
    # to catch — it would make L2 depend on the very thing that assembles it.
    source = "from rocket_physics.simulations import flight\n"
    violations = downward_import_violations(source, own_layer=2)
    assert len(violations) == 1
    assert "simulations" in violations[0]


def test_downward_import_detector_allows_anything_importing_the_cross_cutting_utilities() -> None:
    # errors/progress are layer -1 (§4.4) — always "below" every real layer.
    source = "from rocket_physics.errors import ConfigError\n"
    assert downward_import_violations(source, own_layer=0) == []


def test_downward_import_detector_lets_cross_cutting_utilities_import_nothing_layered() -> None:
    source = "from rocket_physics.types import state\n"
    violations = downward_import_violations(source, own_layer=-1)
    assert len(violations) == 1


def test_the_only_directory_referencing_project_names_outside_src_is_tests_validation() -> None:
    # I6's companion test (§4.3): "no file outside tests/validation/ references them." Scoped to
    # this package's own code tree (src/ + tests/), not dev/docs/ (which legitimately discusses
    # the driving consumer project as process context, same as this very docstring necessarily
    # does) nor .claude/ (agent-kit infrastructure, out of this ticket's scope — same rationale
    # RP-001 used to scope ruff/mypy away from .claude/ and dev/).
    explicitly_allowed = {
        # The *name of a tolerance family*, not a reference to validation data — RP-001's ticket
        # text ("the five families from §10 ... VALIDATION_FX27") fixed that exact identifier.
        str(REPO_ROOT / "tests" / "tolerances.py"),
        str(REPO_ROOT / "tests" / "test_tolerances.py"),  # asserts on that same identifier
        # This file and its module list BANNED_PROJECT_TOKENS/test fixture strings necessarily
        # spell the banned words out loud in order to define and unit-test the detector itself —
        # unavoidable self-reference, the same way a profanity filter's test suite must contain
        # profanity.
        str(Path(__file__).resolve()),
    }

    scanned_roots = [SRC_ROOT, REPO_ROOT / "tests"]
    violations: dict[str, set[str]] = {}
    for root in scanned_roots:
        for path in _iter_py_files(root):
            rel = path.relative_to(REPO_ROOT)
            if rel.parts[:2] == ("tests", "validation") or str(path) in explicitly_allowed:
                continue
            hit = _tokens_mentioned_in_file(path, BANNED_PROJECT_TOKENS)
            if hit:
                violations[str(rel)] = hit
    assert violations == {}


def test_no_module_under_src_imports_a_higher_layer_than_its_own() -> None:
    violations = {
        str(path.relative_to(REPO_ROOT)): hits
        for path in _iter_py_files(SRC_ROOT)
        if (own_layer := layer_of_path(path, SRC_ROOT)) is not None
        and (
            hits := downward_import_violations(
                path.read_text(encoding="utf-8"), own_layer=own_layer
            )
        )
    }
    assert violations == {}


def test_estimation_imports_no_control_dynamics_or_actuator_and_aero_models() -> None:
    # Same layer as `control` and `dynamics`, so the downward rule cannot see these; the filter
    # must stay usable without any of them.
    banned = {
        "rocket_physics.control",
        "rocket_physics.actuators",
        "rocket_physics.dynamics",
        "rocket_physics.models.actuation",
        "rocket_physics.models.aerodynamics",
    }
    violations: dict[str, set[str]] = {}
    for path in _iter_py_files(SRC_ROOT / "estimation"):
        hits = _imported_full_names(path.read_text(encoding="utf-8")) & banned
        if hits:
            violations[str(path.relative_to(REPO_ROOT))] = hits
    assert violations == {}
