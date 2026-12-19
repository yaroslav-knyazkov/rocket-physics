# Scenario migration, stage 4 (aerodynamics build-up)

## Кратко (RU)

- Сценарий, который работал на main, на этой ветке не пройдёт проверку: изменились два места.
- `rocket.geometry` теперь не свободный набор ключей, а типизированные таблицы: `nose`, `forward_tube`, `fins` (плюс необязательные). Старые ключи (`nose_length`, `body_length`, `fin_count`) больше не читаются.
- В `[motor]` нужно добавить `propellant_station` (метры от кончика носа назад, не меньше 0).
- Значения должны быть согласованы: `reference_diameter` = наибольший диаметр геометрии, `reference_area` = пи/4 * d^2, `length` = сумма длин компонентов; станция оперения лежит в пределах корпуса.
- Ниже полный рабочий пример; тест `tests/unit/config/test_migration_hints.py` загружает его и проверяет.
- Сообщения об ошибках теперь подсказывают, что добавить, в каких единицах и от какой точки.

## What changed

A scenario that validated on `main` will fail on this branch for two reasons.

1. **Geometry is typed.** `rocket.geometry` used to be a free-form table such as
   `geometry = { nose_length = 0.5, body_length = 1.5, fin_count = 4 }`. Those keys are
   **no longer used**. Geometry is now made of named tables, and the drag build-up reads them.
2. **`motor.propellant_station` is required.** It is where the propellant sits along the
   rocket.

All lengths are in metres. Every position ("station") is measured in metres **aft of the nose
tip**: the nose tip is 0, and numbers grow toward the tail.

## What to add

| Table | Required fields |
|---|---|
| `[rocket.geometry.nose]` | `length`, `base_diameter` (m), `shape`: `conical`, `ogive`, `ellipsoid`, `power`, `parabolic` or `haack` |
| `[rocket.geometry.forward_tube]` | `length`, `diameter` (m) |
| `[rocket.geometry.fins]` | `count`; `root_chord`, `tip_chord`, `semispan`, `sweep_length`, `thickness` (m); `profile`: `square`, `rounded` or `airfoil`; `station` (m, root leading edge) |

Optional tables: `mid_transition`, `aft_tube`, `tail_transition`, `launch_lug`, and
`surface_roughness_m`.

In `[motor]` add `propellant_station` (m aft of the nose tip, 0 or more).

## Consistency rules

The declared reference values must agree with the geometry (relative tolerance 1e-6). If they
do not, the error names the value to use.

- `rocket.reference_diameter` equals the largest diameter in the geometry.
- `rocket.reference_area` equals pi/4 times that diameter squared.
- `rocket.length` equals the sum of the component lengths (`geometry.total_length`).
- `fins.station` lies on the body: `0 <= station <= total_length`.

A list parameter in a model selection (for example the Mach table of the `tabulated` aero
model) must hold plain finite numbers: no `true`/`false`, no quoted numbers, no NaN or inf.

## Complete example

A generic rocket, round numbers. Diameter 0.1 m, so the area is pi/4 * 0.1^2. Nose 0.4 m plus
tube 1.6 m gives length 2.0 m.

```toml
dynamics = "point"
seed = 1
schema_version = 1

[rocket]
dry_mass = 8.0
reference_diameter = 0.1
reference_area = 0.007853981633974483     # pi/4 * 0.1^2
length = 2.0                              # nose 0.4 + tube 1.6
cg_dry = 1.0
inertia_dry = { roll = 0.02, pitch = 3.0, yaw = 3.0 }

[rocket.geometry.nose]
length = 0.4
base_diameter = 0.1
shape = "ogive"

[rocket.geometry.forward_tube]
length = 1.6
diameter = 0.1

[rocket.geometry.fins]
count = 4
root_chord = 0.15
tip_chord = 0.05
semispan = 0.08
sweep_length = 0.06
thickness = 0.004
profile = "square"
station = 1.8                             # m aft of the nose tip

[rocket.aero]
name = "linearized"
params = { c_x0 = 0.4, c_z_alpha = 2.5 }

[motor]
propellant_mass = 1.5
burn_time = 3.0
nozzle_exit_area = 0.002
cg_offset = 0.1
inertia_contribution = 0.001
propellant_station = 1.6                  # m aft of the nose tip

[motor.thrust_curve]
kind = "samples"
t = [0.0, 1.0, 2.0, 3.0]
F = [600.0, 700.0, 700.0, 0.0]

[site]
latitude = 45.0
longitude = 10.0
elevation = 200.0
rail_length = 4.0
rail_azimuth = 90.0
rail_elevation = 85.0

[environment.atmosphere]
name = "isa"

[environment.wind]
name = "zero"

[environment.gravity.magnitude]
name = "inverse-square"

[environment.gravity.direction]
name = "flat-earth"

[control]
law = "open-loop"
sample_rate_hz = 10.0

[control.sensor]
name = "ideal"

[integration]
max_step = 0.01
```

## If validation still fails

The error lists every problem, and for a missing geometry table or `propellant_station` it adds
a "How to fix" block with the unit and reference point. Fix the listed fields and run again.
