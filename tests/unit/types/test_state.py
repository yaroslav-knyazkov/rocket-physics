"""State: a layout descriptor (index names -> slices), not a per-step object (§5.2, §5.4).

Seam: the public factories (`point_state`, `planar_state`, `sixdof_state`) and the resulting
`State.slices` mapping that every `Trajectory` accessor is built on.
"""

from rocket_physics.types.state import planar_state, point_state, sixdof_state


def test_point_state_is_position_velocity_and_mass() -> None:
    state = point_state()
    assert state.kind == "point"
    assert state.n_state == 7
    assert state.fields == (("pos", 3), ("vel", 3), ("mass", 1))


def test_slices_cover_the_vector_in_field_order_without_gaps_or_overlap() -> None:
    slices = point_state().slices
    assert slices["pos"] == slice(0, 3)
    assert slices["vel"] == slice(3, 6)
    assert slices["mass"] == slice(6, 7)


def test_planar_and_sixdof_are_placeholders_that_prove_the_mechanism_generalises() -> None:
    # §5.4: "do not invest in them" — only n_state/fields need to be correct.
    planar = planar_state()
    assert planar.kind == "planar"
    assert planar.n_state == 7
    assert planar.fields == (
        ("pos", 2),
        ("vel", 2),
        ("pitch", 1),
        ("pitch_rate", 1),
        ("mass", 1),
    )
    assert planar.slices["pos"] == slice(0, 2)
    assert planar.slices["vel"] == slice(2, 4)

    sixdof = sixdof_state()
    assert sixdof.kind == "6dof"
    assert sixdof.n_state == 14
    assert sixdof.slices["quat"] == slice(6, 10)
