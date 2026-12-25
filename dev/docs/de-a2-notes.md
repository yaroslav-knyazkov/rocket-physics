# DE-A2 notes

- `models/mass/properties.py`: `MassProperties.at(mass) -> (x_cg, I)`; own config; exactly one of `propellant_inertia` (scaled by m_p/m_p0) or `grain` (hollow cylinder, constant density, burns from the core, length and outer diameter fixed, propellant CG fixed at `propellant_station_m`).
- `models/aerodynamics/lifting.py`: `BuildupLiftingAero`, `TableLiftingAero` (+ `NormalForceTable`); `LiftingAero` in `protocols.py`. The table does not hold its ends: Mach outside it raises `ModelError` (D4 overrides the "ends held" line of spec 4.4).
- `openrocket/normal_force.py`: fin slope now covers Ma <= 3 (`MAX_MACH`); above raises `ModelError`. Ma <= 1 is unchanged (3.40); Ma >= 1.5 is (3.41) at alpha -> 0, `(A_fin/A_ref) * 2/beta` (K_1 = 2/beta from `openrocket-aero-proposal.md`). Old "Ma > 1 raises" tests were replaced by "Ma > 3 raises" plus supersonic tests.

## Risks / unsourced
- Thesis transonic interpolation (Ma 0.9..1.5) is not in the repo; I used a straight line in Ma between Ma = 1 and Ma = 1.5 (continuity only). Needs the thesis text to confirm.
- Fin CP offset (3.34) is Mach-independent at all Mach numbers (thesis 3.35/3.36 Mach shift never implemented). Supersonic CP is therefore likely too far forward; a table should be used for accuracy.
- K_2 / K_3 (alpha-dependent terms) not implemented: slope is the alpha -> 0 value.
- Existing consumers (`tables.py`: `build_linearized_aero_config`, `build_stability_diagnostics`) now accept Ma up to 3 instead of raising above 1; the old `test_openrocket_tables` tests still pass.
