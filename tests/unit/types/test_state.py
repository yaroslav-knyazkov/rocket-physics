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


def test_planar_and_sixdof_share_the_14_column_rigid_body_layout() -> None:
    # architecture-dof-ekf §3.2: planar keeps full 3D vectors, the plane is a constraint.
    fields = (("pos", 3), ("vel", 3), ("mass", 1), ("quat", 4), ("omega", 3))
    for state, kind in ((planar_state(), "planar"), (sixdof_state(), "6dof")):
        assert state.kind == kind
        assert state.n_state == 14
        assert state.fields == fields
        assert state.slices["quat"] == slice(7, 11)
        assert state.slices["omega"] == slice(11, 14)


def test_every_layout_starts_with_the_point_mass_columns() -> None:
    point = point_state().slices
    for state in (planar_state(), sixdof_state()):
        for name in ("pos", "vel", "mass"):
            assert state.slices[name] == point[name]
