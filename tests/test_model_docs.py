"""The docs <-> code checker (§8.4, RP-007): three both-directions assertions between
`src/rocket_physics/models/` and `dev/docs/latex/models/`.

**Blocking** (user decision, 2026-11-28): runs as part of the default `pytest` invocation like
any other test -- no `pytestmark`/marker filtering here, and no selective `-m docs` run either;
`pyproject.toml`'s `docs` marker entry is unused, kept only for a possible future opt-in suite.
The real-tree tests at the bottom are the ones that actually gate anything; the rest are unit
tests of the detector functions against synthetic `tmp_path` fixtures, the same split
`tests/test_layering.py` uses.
"""

from __future__ import annotations

from pathlib import Path

from check_model_docs import (
    ModelDocsReport,
    check_model_docs,
    eq_labels_in_docs,
    implements_labels_in_src,
    model_family_dirs_in_src,
    model_family_docs_in_tex,
    simtodo_marked_eq_labels,
)

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_ROOT = REPO_ROOT / "src" / "rocket_physics"
DOCS_ROOT = REPO_ROOT / "dev" / "docs" / "latex"


# -- implements_labels_in_src ---------------------------------------------------------------


def test_implements_labels_in_src_finds_a_docstring_reference(tmp_path: Path) -> None:
    module = tmp_path / "isa.py"
    module.write_text(
        "def isa_density(altitude_m):\n"
        '    """ISA density below the tropopause.\n\n'
        "    Implements: eq:atmosphere:isa-density\n"
        "    Docs: docs/models/atmosphere.tex\n"
        '    """\n',
        encoding="utf-8",
    )
    labels = implements_labels_in_src(tmp_path)
    assert labels == {"eq:atmosphere:isa-density": module}


def test_implements_labels_in_src_finds_every_reference_across_files(tmp_path: Path) -> None:
    (tmp_path / "a.py").write_text('"""Implements: eq:gravity:magnitude"""\n', encoding="utf-8")
    (tmp_path / "b.py").write_text('"""Implements: eq:thrust:curve"""\n', encoding="utf-8")
    labels = implements_labels_in_src(tmp_path)
    assert set(labels) == {"eq:gravity:magnitude", "eq:thrust:curve"}


def test_implements_labels_in_src_is_empty_for_a_module_with_no_reference(tmp_path: Path) -> None:
    (tmp_path / "clean.py").write_text('"""No physics cited here."""\n', encoding="utf-8")
    assert implements_labels_in_src(tmp_path) == {}


# -- eq_labels_in_docs -----------------------------------------------------------------------


def test_eq_labels_in_docs_finds_an_eq_label(tmp_path: Path) -> None:
    tex = tmp_path / "atmosphere.tex"
    tex.write_text(
        "\\subsection{Atmosphere}\n\\label{model:atmosphere}\n\n"
        "\\label{eq:atmosphere:isa-density}\n",
        encoding="utf-8",
    )
    assert eq_labels_in_docs(tmp_path) == {"eq:atmosphere:isa-density": tex}


def test_eq_labels_in_docs_ignores_non_eq_labels(tmp_path: Path) -> None:
    (tmp_path / "gravity.tex").write_text(
        "\\label{model:gravity}\n\\label{sec:gravity-overview}\n", encoding="utf-8"
    )
    assert eq_labels_in_docs(tmp_path) == {}


def test_eq_labels_in_docs_scans_every_tex_file_in_the_tree(tmp_path: Path) -> None:
    (tmp_path / "models").mkdir()
    (tmp_path / "models" / "a.tex").write_text("\\label{eq:a:one}\n", encoding="utf-8")
    (tmp_path / "models" / "b.tex").write_text("\\label{eq:b:one}\n", encoding="utf-8")
    assert set(eq_labels_in_docs(tmp_path)) == {"eq:a:one", "eq:b:one"}


# -- simtodo_marked_eq_labels ------------------------------------------------------------------


def test_simtodo_marked_eq_labels_flags_a_label_followed_by_simtodo(tmp_path: Path) -> None:
    tex = tmp_path / "wind.tex"
    tex.write_text(
        "\\label{eq:wind:power-law}\n"
        "v = v_{ref} (h/h_{ref})^\\alpha\n"
        "\\simtodo{not implemented yet}\n",
        encoding="utf-8",
    )
    assert simtodo_marked_eq_labels(tmp_path) == {"eq:wind:power-law"}


def test_simtodo_marked_eq_labels_does_not_flag_an_implemented_label(tmp_path: Path) -> None:
    tex = tmp_path / "gravity.tex"
    tex.write_text(
        "\\label{eq:gravity:magnitude}\ng = g_0\n\\label{eq:gravity:next}\n",
        encoding="utf-8",
    )
    assert simtodo_marked_eq_labels(tmp_path) == set()


def test_simtodo_marked_eq_labels_does_not_leak_across_the_next_label(tmp_path: Path) -> None:
    # The \simtodo here belongs to the *second* label's equation, not the first -- the window
    # for eq:a:one is bounded by the position of eq:a:two, whatever kind of label that is.
    tex = tmp_path / "a.tex"
    tex.write_text(
        "\\label{eq:a:one}\nclean equation\n\\label{eq:a:two}\nanother equation\n\\simtodo{todo}\n",
        encoding="utf-8",
    )
    assert simtodo_marked_eq_labels(tmp_path) == {"eq:a:two"}


# -- model_family_dirs_in_src / model_family_docs_in_tex --------------------------------------


def test_model_family_dirs_in_src_finds_packages_only(tmp_path: Path) -> None:
    (tmp_path / "atmosphere").mkdir()
    (tmp_path / "atmosphere" / "__init__.py").write_text("", encoding="utf-8")
    (tmp_path / "registry.py").write_text("", encoding="utf-8")  # a file, not a family package
    (tmp_path / "__pycache__").mkdir()  # no __init__.py -- naturally excluded
    assert model_family_dirs_in_src(tmp_path) == {"atmosphere"}


def test_model_family_docs_in_tex_finds_tex_stems(tmp_path: Path) -> None:
    (tmp_path / "atmosphere.tex").write_text("", encoding="utf-8")
    (tmp_path / "gravity.tex").write_text("", encoding="utf-8")
    assert model_family_docs_in_tex(tmp_path) == {"atmosphere", "gravity"}


# -- check_model_docs: the three assertions, combined ------------------------------------------


def _make_tree(tmp_path: Path) -> tuple[Path, Path]:
    src_root = tmp_path / "src"
    docs_root = tmp_path / "docs"
    (src_root / "models").mkdir(parents=True)
    (docs_root / "models").mkdir(parents=True)
    return src_root, docs_root


def test_check_model_docs_is_clean_when_everything_matches(tmp_path: Path) -> None:
    src_root, docs_root = _make_tree(tmp_path)
    family = src_root / "models" / "atmosphere"
    family.mkdir()
    (family / "__init__.py").write_text("", encoding="utf-8")
    (docs_root / "models" / "atmosphere.tex").write_text(
        "\\label{model:atmosphere}\n", encoding="utf-8"
    )
    report = check_model_docs(src_root=src_root, docs_root=docs_root)
    assert report == ModelDocsReport(
        missing_doc_labels=(),
        undocumented_eq_labels=(),
        families_missing_docs=(),
        families_missing_code=(),
    )
    assert report.is_clean()


def test_check_model_docs_flags_an_implements_line_with_no_matching_doc_label(
    tmp_path: Path,
) -> None:
    src_root, docs_root = _make_tree(tmp_path)
    family = src_root / "models" / "atmosphere"
    family.mkdir()
    (family / "__init__.py").write_text("", encoding="utf-8")
    (family / "isa.py").write_text(
        '"""Implements: eq:atmosphere:isa-density"""\n', encoding="utf-8"
    )
    (docs_root / "models" / "atmosphere.tex").write_text(
        "\\label{model:atmosphere}\n", encoding="utf-8"
    )
    report = check_model_docs(src_root=src_root, docs_root=docs_root)
    assert report.missing_doc_labels == ("eq:atmosphere:isa-density",)
    assert not report.is_clean()


def test_check_model_docs_is_satisfied_once_the_doc_label_is_added(tmp_path: Path) -> None:
    src_root, docs_root = _make_tree(tmp_path)
    family = src_root / "models" / "atmosphere"
    family.mkdir()
    (family / "__init__.py").write_text("", encoding="utf-8")
    (family / "isa.py").write_text(
        '"""Implements: eq:atmosphere:isa-density"""\n', encoding="utf-8"
    )
    (docs_root / "models" / "atmosphere.tex").write_text(
        "\\label{model:atmosphere}\n\\label{eq:atmosphere:isa-density}\n", encoding="utf-8"
    )
    report = check_model_docs(src_root=src_root, docs_root=docs_root)
    assert report.missing_doc_labels == ()
    assert report.undocumented_eq_labels == ()


def test_check_model_docs_flags_an_eq_label_the_code_never_cites(tmp_path: Path) -> None:
    src_root, docs_root = _make_tree(tmp_path)
    family = src_root / "models" / "wind"
    family.mkdir()
    (family / "__init__.py").write_text("", encoding="utf-8")
    (docs_root / "models" / "wind.tex").write_text(
        "\\label{model:wind}\n\\label{eq:wind:power-law}\n", encoding="utf-8"
    )
    report = check_model_docs(src_root=src_root, docs_root=docs_root)
    assert report.undocumented_eq_labels == ("eq:wind:power-law",)


def test_check_model_docs_does_not_flag_a_simtodo_marked_eq_label(tmp_path: Path) -> None:
    src_root, docs_root = _make_tree(tmp_path)
    family = src_root / "models" / "wind"
    family.mkdir()
    (family / "__init__.py").write_text("", encoding="utf-8")
    (docs_root / "models" / "wind.tex").write_text(
        "\\label{model:wind}\n\\label{eq:wind:power-law}\n\\simtodo{derived, not implemented}\n",
        encoding="utf-8",
    )
    report = check_model_docs(src_root=src_root, docs_root=docs_root)
    assert report.undocumented_eq_labels == ()
    assert report.is_clean()


def test_check_model_docs_flags_a_family_with_code_but_no_doc(tmp_path: Path) -> None:
    src_root, docs_root = _make_tree(tmp_path)
    family = src_root / "models" / "sensors"
    family.mkdir()
    (family / "__init__.py").write_text("", encoding="utf-8")
    report = check_model_docs(src_root=src_root, docs_root=docs_root)
    assert report.families_missing_docs == ("sensors",)
    assert report.families_missing_code == ()


def test_check_model_docs_flags_a_doc_with_no_matching_family(tmp_path: Path) -> None:
    src_root, docs_root = _make_tree(tmp_path)
    (docs_root / "models" / "orphan.tex").write_text("\\label{model:orphan}\n", encoding="utf-8")
    report = check_model_docs(src_root=src_root, docs_root=docs_root)
    assert report.families_missing_code == ("orphan",)
    assert report.families_missing_docs == ()


def test_check_model_docs_does_not_flag_a_reservedfamily_marked_doc(tmp_path: Path) -> None:
    src_root, docs_root = _make_tree(tmp_path)
    (docs_root / "models" / "orphan.tex").write_text(
        "\\label{model:orphan}\n\\reservedfamily{no code package expected}\n", encoding="utf-8"
    )
    report = check_model_docs(src_root=src_root, docs_root=docs_root)
    assert report.families_missing_code == ()
    assert report.families_missing_docs == ()
    assert report.is_clean()


# -- real-tree guard: the actual repo state, right now -----------------------------------------


# These equations are cited by `Implements:` in code but their LaTeX is written on the remote
# branch `latex-rework` and is not on main yet. Delete an entry when its LaTeX lands on main
# (the guard test below fails if you forget).
PENDING_DOC_LABELS = frozenset(
    {
        "eq:actuation:allocation",
        "eq:actuation:rate-limit",
        "eq:actuation:wheel-body",
        "eq:actuation:wheel-torque",
        "eq:actuators:brake-force",
        "eq:actuators:wheel-moment",
        "eq:aero:airbrake-models",
        "eq:control:coast-gain",
        "eq:control:coast-time",
        "eq:control:drag-needed",
        "eq:estimation:predict",
        "eq:estimation:update",
        "eq:estimation:vertical-model",
        "eq:montecarlo:ellipse",
        "eq:montecarlo:std-error",
        "eq:sensors:baro-error",
        "eq:sensors:baro-height",
        "eq:sensors:reading",
        "eq:sensors:specific-force",
        "eq:thrust:pressure-correction",
        # DE-A2 (equations in dev/docs/latex-pending/de-a2.tex)
        "eq:aero:fin-cna-supersonic",
        "eq:mass:cg-of-mass",
        "eq:mass:grain-inertia",
        "eq:mass:inertia-of-mass",
        # DE-S1 (equations in dev/docs/latex-pending/de-s1.tex)
        "eq:sensors:baro",
        "eq:sensors:gauss-markov",
        "eq:sensors:gps",
        "eq:sensors:imu-truth",
        "eq:sensors:inertial",
        "eq:sensors:mag",
        # DE-S2 (equations in dev/docs/latex-pending/de-s2.tex)
        "eq:flight:zero-roll-frame",
        "eq:flight:zero-roll-rate",
        # DE-E2 (equations in dev/docs/latex-pending/de-e2.tex)
        "eq:estimation:triad",
        "eq:estimation:liftoff",
        # DE-E5 (equations in dev/docs/latex-pending/de-e5.tex)
        "eq:estimation:liftoff-relative",
        "eq:sensors:kinematic-alpha",
        # EKF tuning (equations in dev/docs/latex-pending/ekf-tune.tex)
        "eq:estimation:midpoint-strapdown",
        "eq:estimation:pad-covariance",
        # DE-E4 (equations in dev/docs/latex-pending/de-e4.tex)
        "eq:estimation:ekf-noise-from-specs",
        # DE-E3 (equations in dev/docs/latex-pending/de-e3.tex)
        "eq:estimation:gps-replay",
        # DE-E1
        "eq:estimation:ekf-error",
        "eq:estimation:ekf-predict",
        "eq:estimation:ekf-q",
        "eq:estimation:ekf-update",
        "eq:estimation:gate",
        # DE-A3 (equations in dev/docs/latex-pending/de-a3.tex)
        "eq:aero:axial",
        "eq:aero:damping",
        "eq:aero:flow-angles",
        "eq:aero:normal-force",
        "eq:aero:normal-moment",
        "eq:aero:roll",
        "eq:flight:jet-damping",
        "eq:flight:rigid-loads",
        "eq:thrust:misalignment",
        # DE-A5 (equations in dev/docs/latex-pending/de-a5.tex)
        "eq:aero:axial-multiplier",
        "eq:aero:body-lift",
        "eq:aero:busemann",
        "eq:aero:fin-cna-transonic",
        "eq:aero:fin-cp-mach",
        "eq:aero:normal-force-alpha",
        # DE-A4 (equations in dev/docs/latex-pending/de-a4.tex)
        "eq:flight:planar-constraint",
        "eq:rail:attitude",
        # DE-R1 (equations in dev/docs/latex-pending/de-r1.tex)
        "eq:projection:air-plane",
        "eq:projection:attitude",
    }
)


def test_the_real_docs_models_tree_matches_the_real_src_models_tree() -> None:
    report = check_model_docs(src_root=SRC_ROOT, docs_root=DOCS_ROOT)
    unexpected = set(report.missing_doc_labels) - PENDING_DOC_LABELS
    assert not unexpected, f"code cites labels missing from the LaTeX: {sorted(unexpected)}"
    # Every other check stays strict: only the missing-label list is relaxed.
    assert not (
        report.undocumented_eq_labels
        or report.families_missing_docs
        or report.families_missing_code
    ), report


def test_pending_doc_labels_are_still_missing_from_the_latex() -> None:
    landed = PENDING_DOC_LABELS & set(eq_labels_in_docs(DOCS_ROOT))
    assert not landed, (
        f"LaTeX now has these labels, remove them from PENDING_DOC_LABELS: {sorted(landed)}"
    )
