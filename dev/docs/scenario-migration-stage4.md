# Scenario migration, stage 4 (aerodynamics build-up)

## Кратко (RU)

- Сценарий, который работал на main, на этой ветке не пройдёт проверку: изменились два места.
- `rocket.geometry` теперь не свободный набор ключей, а типизированные таблицы: `nose`, `forward_tube`, `fins` (плюс необязательные). Старые ключи (`nose_length`, `body_length`, `fin_count`) больше не читаются.
- В `[motor]` нужно добавить `propellant_station` (метры от кончика носа назад, не меньше 0).
- Значения должны быть согласованы: `reference_diameter` = наибольший диаметр геометрии, `reference_area` = пи/4 * d^2, `length` = сумма длин компонентов; станция оперения лежит в пределах корпуса.
- Версия схемы 2: полёт считается векторной моделью материальной точки. Файл с `schema_version = 1` отклоняется с подсказкой: поменять на 2, остальные поля те же и физика та же. Меняется только вид сохранённой траектории (`pos, vel, mass` вместо `x, y, h, V, theta, psi, mass`), параметра `d` больше нет.
- Ниже полный рабочий пример; тест `tests/unit/config/test_migration_hints.py` загружает его и проверяет.
- Старую строку `geometry = {...}` нужно удалить (иначе ошибка TOML); правило оперения: `fins.station + fins.root_chord <= total_length`.
- Сообщения об ошибках теперь подсказывают, что добавить, в каких единицах и от какой точки.

## What changed

A scenario that validated on `main` will fail on this branch for two reasons.

1. **Geometry is typed.** `rocket.geometry` used to be a free-form table such as
   `geometry = { nose_length = 0.5, body_length = 1.5, fin_count = 4 }`. Those keys are
   **no longer used**, and the old `geometry = { ... }` line must be **deleted** from the file: if it
stays next to `[rocket.geometry.nose]`, the file is not valid TOML ("Cannot declare ... twice").
Geometry is now made of named tables. The drag build-up reads them; with a `linearized` or
`tabulated` aero model nothing reads them except the consistency checks below, so approximate
values are fine there.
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
- The fins fit on the body: `fins.station + fins.root_chord <= total_length`.

A list parameter in a model selection (for example the Mach table of the `tabulated` aero
model) must hold plain finite numbers: no `true`/`false`, no quoted numbers, no NaN or inf.

## Complete example

A generic rocket, round numbers. Diameter 0.1 m, so the area is pi/4 * 0.1^2. Nose 0.4 m plus
tube 1.6 m gives length 2.0 m.

```toml
dynamics = "point"
seed = 1
schema_version = 2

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

## Schema version 2: the flight is the vector point mass

A scenario with `schema_version = 1` is refused. The error says what to do: **change it to
`schema_version = 2`**. No other field changed and the physics is the same (the flight now
integrates position and velocity as vectors in the launch-site axes; the V/theta form is gone).

What does change for a caller:

- A stored result has the trajectory columns `(pos, vel, mass)`, in North, East, Down from the
  pad, instead of `(x, y, h, V, theta, psi, mass)`. Results saved with version 1 must be run again.
  Use the accessors (`altitude`, `speed`, `downrange`, `flight_path_angle`, `heading`,
  `position_site`, `velocity_site`) instead of raw columns.
- The spatial dimension `d` no longer exists: the model is always 3D, and a vertical flight is a
  rail at 90 degrees. `run_flight_from_scenario(..., d=...)` is gone.
- `rail_length` must be finite and positive (`inf` is refused).
- New in the result: `apogee_agl` (height above the pad, per member), `landings` (per member, `None`
  if the member did not land), and `metrics["apogee_agl"]`. `metrics["apogee"]` is unchanged: height
  above sea level.

## If validation still fails

The error lists every problem, and for a missing geometry table or `propellant_station` it adds
a "How to fix" block with the unit and reference point. Fix the listed fields and run again.
