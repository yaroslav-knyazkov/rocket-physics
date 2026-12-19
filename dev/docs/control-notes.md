## Кратко (RU)

- Заметки по слайсам CTL-0..CTL-4 (датчики, фильтр, воздушные тормоза, маховики) по схеме J: приводы
  это адаптеры вокруг ракеты (`actuators/`), ракета знает только контракт `VehicleState -> Loads`.
- Тормоз даёт добавку сопротивления `increment(flow, ext)`; `AirbrakeAero` убран. Маховики: отдельный
  привод с собственным состоянием `h`; уравнение тела больше не знает про маховики.
- Контракт сделан единым для обоих приводов: у каждого есть `initial_state`/`state_rate` (у тормоза
  пустое состояние) и `max_step`. Одноосевой запуск (`run_one_axis`) убран: он частный случай `run_rotation`.
- LaTeX не трогали; строк `Implements:` нет, только `Docs:`.

## CTL-0 Layers and packages

- `tools/layers.py`: `estimation`, `control`, `actuators` = 2.
- Empty packages: `estimation/`, `control/`, `models/sensors/`, `models/actuation/`.
- Test `test_estimation_imports_no_control_dynamics_or_actuator_and_aero_models` (also bans `actuators`).
- `tests/test_model_docs.py` stays green: `sensors.tex` and `actuation.tex` exist, no `Implements:` used.

## CTL-1 Sensors

- `config/sensors.py` (`SensorSpec`), `models/sensors/noisy.py`, `models/sensors/quantities.py`.
- The bias is drawn at build time even when `bias_std = 0` (the stream layout does not depend on the spec).
- 15 tests (`tests/unit/models/test_sensors.py`), all green.
- Spec test 3 clause "draws do not depend on max_step" belongs to the loop (CTL-6): the sensor draws once per
  `measure` call, nothing else.

## CTL-2 Estimation

- `estimation/kalman.py` (`Gaussian`, `predict`, `update`, Joseph form), `vertical.py`, `pressure_height.py`.
- Consistency test (200 seeded runs): mean NEES 2.93 (accept 2.5..3.5).
- `isa_height` round trip over 5000 random heights: below 1 mm. `height_std` matches the numerical slope dh/dp.
- `acceleration_std >= 0.3` is advice in the `vertical.py` docstring, not enforced.
- `height above pad = isa_height(p) - isa_height(p_pad)` has no helper (spec names none); CTL-6 writes it inline.
- `Isa` returns optional fields, so `pressure_height.py` has two `assert ... is not None` for mypy.

## CTL-3 Air brakes (section J)

- `config/airbrake.py` (`Airbrake`: `max_rate`, `max_extension`, `drag`; `AirbrakeDragSelection`, family
  `airbrake_drag`), `models/aerodynamics/airbrake.py` (4 drag models giving `increment(flow, ext)`,
  `flat_plate_slope`), `models/actuation/rate_limited.py`, `control/held.py`,
  `actuators/interface.py`, `actuators/airbrake.py` (`AirbrakeActuator`).
- `table`: `increment = C_D(M, alpha, ext) - C_D(M, alpha, 0)`; the closed brake adds exactly 0 for all four.
- Apogee test (standalone, no flight): `solve_ivp` with body drag plus `AirbrakeActuator.loads`, rel 1e-8
  against `ln(1 + k v^2/g)/(2k)`.
- Registry family `airbrake_drag`; `tests/unit/test_api.py::test_list_models_returns_the_builtin_adapters`
  also updated (the registered set grew; `api.py` itself is untouched).
- `ActuationModel` has `position(start, command, elapsed)`; scalars allowed.
- A table with a wrong length or bad axes raises `ConfigError` when the model is built.
- Linearized/table models set `depends_on_mach = True` always (no check for a constant table).
- Stale: `models/README.md` still says there is no actuation/sensors package (not in this slice's files).

## CTL-4 Reaction wheels (section J)

- Parts: `models/actuation/reaction_wheel.py` (`Wheel`, `motor_torque`, `allocate`, `axes_matrix`,
  `max_safe_step`). Adapter: `actuators/reaction_wheels.py` (`ReactionWheels`: moment
  `-A tau - omega x (A h)`, state `h`, `body_inertia(cad)`, `momentum_ned`). Equations:
  `dynamics/rotational.py::rigid_body_rates(q, omega, moment, inertia)` (no wheels in it) and
  `dynamics/attitude.py::quaternion_rate`. Run: `simulations/rotation.py::run_rotation(inertia,
  actuator, t_grid, controller, ...)`.
- Contract choice (J allowed it): every actuator has `initial_state(vehicle)`, `state_rate(vehicle,
  state)`, `loads(vehicle, state)` and `max_step`; the brake has an empty state. So the rotation run needs no
  special case for wheels, and the flight wrapper (CTL-6) can treat both alike. `max_step` carries the
  "refuse a step above the motor fade-out time" rule without the run knowing about wheels.
- `run_one_axis` / `one_axis_rates` are dropped: one wheel on x with spin about x is `run_rotation` (the D.2
  tests run exactly that, closed forms `omega = -u t / I_b`, `Omega = u t (1/J + 1/I_b)`, and `I_b omega + h`
  constant to 1e-12 with friction).
- `VehicleState` fields the rotation run does not have (air velocity, mass, density) are zeros.
- Numbers: momentum in NED constant to 1e-9 (skew pyramid, friction, running motors); gyroscopic sign test
  agrees with `lambda = ((I_a - I_t) p + h)/I_t` to 1e-9; at the speed limit the body accelerates at
  `M / inertia` within 2% and `Omega <= Omega_max (1 + 1e-6)`.
- Controller returns the body torque wanted (3,), `allocate` shares it; `external_torque(t)` is in rocket axes.
- Demos in `examples/`, run by `tests/test_examples.py` (kalman: RMS height error raw 2.7 m, filtered 0.5 m,
  bias 0.32 vs 0.30; wheels: momentum drift 2e-9).
