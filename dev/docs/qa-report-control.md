# QA report: control, sensors, filter, air brakes, wheels

## Кратко (RU)

- Вердикт: можно сливать после решения по двум пунктам; блокеров нет. Полный pytest: 1288 passed, 6 skipped; ruff чист; mypy только известная ошибка barrowman.py:96.
- Всё посчитано независимо (свой solve_ivp, своя ISA, свой фильтр, свои маховики): полёт без управления совпадает с cb5d8fc с точностью до поправки на выгорании (+0.05 м при шаге 0.01, +0.26 м при 0.05); трение на рельсе, коррекция тяги, расход по кривой, посадка, датчики, планировщик, силы тормозов, маховики совпадают с независимым счётом до 1e-5 и лучше.
- Major F1 (конструктивный): фильтр считает наклон оси равным углу рельса; в ветре ось поворачивается (74 градуса на выгорании для рельса 85), ошибка скорости 1.5 м/с (3.1 макс) при заявленной 0.19; апогей промахивается на -4..-12 м (идеальные датчики) и +5..+14 м (с шумом) в наклонных полётах с ветром. В вертикальном полёте промах 0.06 м (идеально) и около 2 м (шум).
- Major D1: один и тот же AirbrakeActuator во втором полёте даёт мусор (раскрытие -22.8), без ошибки.
- Смещение акселерометра как вертикальное (без sin(угла)): влияние < 1e-3 м и м/с при 80 и 85 градусах, чинить не нужно.
- Задержка 0.5 с: при жёсткой цели (1850 при свободных 2084 и полностью открытых 1803) ошибка 2.2 м -> 15.9 м; StartAhead возвращает 9.7 м (1900: 3.3 -> 0.6). Заметки разработчика "задержка почти не важна" верны только для мягких целей.
- Minor: start_time=0 молча выключает управление; `rail_exit_speed` 0 для не покинувшего рельс; строка лога на выгорании отстаёт на шаг; нулевой шум барометра даёт sigma 0; неизвестные ключи конфига молча игнорируются; несколько ошибок неясны (см. таблицу дефектов).
- Добавлен tests/unit/simulations/test_qa_control.py (25 тестов + 2 strict xfail на D1, D2).
- ПЕРЕПРОВЕРКА ИСПРАВЛЕНИЙ (в конце файла): можно сливать, блокеров и major нет. Полёты без управления побитово равны 823e979 (демо, вертикаль, сильный ветер, парашют, Монте-Карло 4 образца); управляемые отличаются только полом сигмы барометра F2 (до 1.9 м апогея при идеальных датчиках) и одной исправленной строкой лога. D1-D4, M1-M4, M7, F2 воспроизведены на старом коде и устранены. LaTeX: ссылки целы, скобки сбалансированы, числа сходятся. Остаток: R1 (minor) собственный актуатор без reset() даёт голый AttributeError, лучше сделать читаемую ConfigError; R2 NaN-команда без ясной причины; R4 отказ от лишних ключей только в блоках control/airbrake.

## Verdict

No blockers. Two majors: F1 (design limit of the vertical filter in windy flights) and D1 (actuator reuse). The rest is minor. Details
and the defect table are at the end.

## Results by check

Method: own scripts in the scratch dir (own ISA, own thrust curve and drag table, `scipy.integrate.solve_ivp`, rtol 1e-10),
compared with the library. Old code = `git archive cb5d8fc` into scratch (read-only use of git).

### 1. Flight without control vs cb5d8fc (PASS)

Demo rocket, vertical, still air / 85 deg rail with wind, step 0.01 and 0.05:

| case | apogee old | apogee new | diff | end mass old -> new |
|---|---|---|---|---|
| vertical, 0.01 | 2084.1870 | 2084.2382 | +0.051 m | 7.999333 -> 8.000000 |
| vertical, 0.05 | 2083.9798 | 2084.2360 | +0.256 m | 7.996667 -> 8.000000 |
| tilt+wind, 0.01 | 1968.4546 | 1968.5023 | +0.048 m | same |
| tilt+wind, 0.05 | 1968.2619 | 1968.5009 | +0.239 m | same |

Landing speed changes by 0.0003 to 0.0013 m/s, landing time by -0.002 to -0.008 s. The new code is step independent to 0.003 m
(old: 0.2 m). Cause is the burnout fix (old code burned extra `mdot dt/6` per flight). Nothing else differs.
Independent `solve_ivp` (events split at burnout 3.2 s): apogee 2084.23819 m (rtol 1e-10), code at step 0.01: 2084.23816 m. Burnout
state agrees (470.604 m, 235.613 m/s).

### 2. Small flight features (PASS, one minor)

- Rail friction: own 1-D rail integrator (static threshold, sliding mu N, N from the force perpendicular to the rail, wind-relative
  drag) vs `rail_exit_speed`: el 85/70/60, mu 0, 0.3, 0.5, 0.8, 100, wind x1..x40. Max difference 3e-5 m/s
  (e.g. 26.60337 / 26.60337, 26.09632 / 26.09635, mu=100: 13.86118 / 13.86117). mu 200 (capacity 1585 N > push 949 N): rocket stays,
  apogee 0, as the static threshold requires.
- Pressure-corrected thrust (F + (p_ref - p) A_e during burn only), propellant use from the curve (m_p F/I_tot, I_tot 2586 N s),
  all 6 combinations (p_ref none/101325/90000, constant-rate/thrust-curve): apogee agrees with own ivp to 1e-4 m (2135.2066 vs 2135.2067);
  mass history during the burn to 4e-13 (constant) / 1.3e-8 (curve; sampling of mine); end mass 8.000000000. After burnout
  acceleration <= -13.2 m/s^2 (no thrust leak). Mass at 0.05..3.2 s equals m0 - m_p I(t)/I_tot to 1e-8.
- Landing (no chute, vertical): landing time 42.76550 s and speed 149.4773 m/s equal own ivp (to 1e-5), at steps 0.1, 0.05, 0.01
  (the landing is located exactly). `integration.duration` 15 gives last t = 15.0; keyword `flight_duration_s=12` overrides it.
- Combination (friction 0.2 + p_ref + curve + tilt + wind): runs, apogee 2016.870 at both 0.05 and 0.01 steps, landing 6.867 m/s.
- Minor M1: `rail_exit_speed` is 0.0 (not NaN or absent) for a rocket that never leaves the rail (mu=200): `march.py:208` sets the
  exit speed of every member still on the rail at the end to its speed. Misleading but harmless.

### 3. Sensor readings along a flight (PASS, one minor)

Spy sensing (subclass of `VerticalSensing`) recorded every reading; hand value = own `(T(t) - D)/m` with own ISA, thrust curve, drag
table and wind profile, evaluated at the recorded true state; barometer hand value = own ISA pressure at 700 m + height.

- Rail (t=0): 112.0690 = 1040/9.28 (vertical, exactly); burn t=0.5/1/3 s: 122.3719 / 104.4595 / 29.5725, hand identical to 4 decimals;
  coast t=5/10/20 s: -11.9722 / -3.3335 / -0.0001, identical. Tilt + wind: agree to <= 2e-3 m/s^2 (my hand value ignores that on the
  rail the axis is the rail, not the air direction; the code is right). Barometer: max |reading - hand| = 0.0 Pa over 2000 readings.
- After the apogee drogue opens, the accelerometer reads the canopy drag (up to 180-200 m/s^2): expected, the loop has ended by then.
- Noise statistics (100 Hz accelerometer, 50 Hz barometer, 40 s): accelerometer sigma about the mean 0.502 (spec 0.5), mean = drawn
  bias -0.162 (bias_std 0.3); barometer sigma 7.952 Pa (spec 8), mean -0.159 Pa. 
- Reproducible: same seed -> identical readings; other seed differs; `max_step` 0.05 vs 0.02: identical noise sequences (max
  difference 0.0, same counts 10106 / 5053).
- Minor M2: logs at the burnout grid point. The sample at t = 3.2 (the burn time is a grid "jump") shows the state of the step that
  starts at 3.15: `estimated_height` at t=3.2 is 458.8 m (filter at 3.15 + coasted) while the filter at 3.2 and the truth say
  470.6 m, speed 236.8 vs 235.7. One log row per flight, only the log (own replay of the filter matches the library at every other
  sample). Cause: `FlightControl.histories` uses the row with time <= sample and the step after the jump starts 1e-12 s after it.

### 4. The filter (PASS with design limits; two findings)

Independent Kalman filter (own code from the docstring: state [h, v, b], accelerometer as input with the mean of the last two
readings, Joseph update, own ISA inversion and own `dh = dp R T/(p g)`), fed the recorded readings, compared with the library's logged
estimate at every controller start (336 samples): max |dh| 4e-3 m and |dv| 4e-3 m/s except the log row of M2. Includes the case
accelerometer 100 Hz / barometer 7 Hz (335 samples, agreement likewise after M2 row).

Errors against the truth (rms / max, `n` ~ 330 starts from burnout to the estimated apogee). Rows 1-5 (first run) include the M2
log row, which gives a 11-12 m height error in one sample (that is the max); the tilt rows (6-9) are from the second run with M2
left out. Without the M2 sample the vertical rows are about 0.2-0.3 m rms height (the 80 Pa barometer bias case about 1 m).

| case | height rms / max (m) | speed rms / max (m/s) |
|---|---|---|
| vertical rail, noisy (0.5 m/s^2, bias_std 0.3, 8 Pa), 20/20 Hz | 0.67 / 11.8 (M2 row) | 0.17 / 1.19 |
| vertical, accelerometer bias 1.0 (bias_std 0) | 0.66 / 11.7 (M2 row) | 0.18 / 1.26 |
| vertical, barometer bias 80 Pa | 1.51 / 12.1 (M2 row) | 0.22 / 1.00 |
| vertical, accel 100 Hz, baro 7 Hz | 0.27 / 2.76 | 0.11 / 0.40 |
| vertical, baro noise 0, accel noisy | 0.65 / 11.8 (M2 row); sigma_h reports 0.000 | 0.08 / 1.28 |
| rail 85 deg, wind (demo wind), noisy | 1.08 / 2.05 | 1.52 / 3.10 |
| rail 80 deg, wind | 1.78 / 3.15 | 2.56 / 5.04 |
| rail 85 deg, no wind | 0.19 / 0.53 | 0.17 / 0.51 |
| rail 80 deg, no wind | 0.32 / 0.70 | 0.36 / 0.75 |

- F1 (major, design limit): the filter takes the tilt of the rocket axis as the rail elevation for the whole climb. With wind the
  axis turns into the relative wind: elevation 74.3 deg at burnout, 65.0 deg at 10 s, -10 deg at 20 s for an 85 deg rail. The speed
  error is then 1.5 m/s rms (3.1 max) against a reported sigma of 0.19: chi^2/dof 60. Own replay with the true axis elevation in
  place of the rail's: 0.14 m/s rms (0.41 max). Without wind the effect is small (0.17 m/s at 85 deg, 0.36 at 80 deg). The docs say
  tilt is "an error covered by acceleration_std >= 0.3": it is not covered in windy flights (error about 8 sigma). Needs a decision: attitude
  input (axis elevation from a gyro/estimate) or a clear caveat in the docs; effect on the apogee is in check 6.
- (a) Axial bias treated as vertical (no sin(elevation)): the effect is negligible. With a bias of 1.0 m/s^2 the vertical bias is
  0.985 (80 deg) / 0.996 (85 deg) of it; the filter simply learns the vertical bias. Own filter with `F` bias column scaled by sin(el)
  against the library's: height / speed errors differ by < 1e-3 m and 1e-3 m/s at both 80 and 85 deg. Does NOT need fixing. (The same
  filter variant with the true axis elevation is the one that matters, F1.)
- F2 (minor): the reported sigma is too small with no barometer noise (`noise_std = 0`: sigma_h = 0.000, the filter then trusts the
  barometer completely and the process noise of the height vanishes). No NaN, no exception. Consider a floor like for the accelerometer
  (`MIN_ACCELERATION_STD`), or document it.
- Wrong barometer bias (80 Pa): pad calibration cancels most of it, residual about 1 m rms in height. Consistent with the docstring.
- Very different rates (100 Hz / 7 Hz): stable, sigma_h 0.28 m, chi^2 0.8 / 0.55.

### 5. Scheduler (PASS)

Direct `Scheduler` runs plus flights with a spy controller / spy actuator (scripts `c5_sched.py`, `c5_spy.py`).

- Semantics: 10 Hz, latency 0.25: starts 0.0, 0.3, 0.6, 0.9, results 0.25, 0.55, 0.85. 1 Hz, latency 2.5 s: starts 0, 3, 6, 9, results
  2.5, 5.5, 8.5. Latency equal to the period: no start skipped; a start at the instant a result lands sees that result (publish
  first). Latency 0: start and publish at the same time. Equal times: sensor start, sensor publish, controller start; a result due
  at 0.1 comes before the sensor start at 0.1.
- 13 rates (7, 33.3, 10, 100, 50, 0.1, 333.33, 240, 0.7, 1/3, 99.99, 3.7, 13 Hz) x 4 start times (0, 3.2, 3.2000000000000006, 0.1) over
  120 s: number of starts = floor((120 - start) rate + 1e-9) + 1 in every case, times are exactly `start + k/rate`, strictly
  increasing, none beyond 120 s, and all are on `make_step_grid(..., extra_points=times)` (smallest step 3.1e-4 s for 99.99 Hz,
  otherwise >= 1e-3 s). Skipped starts for latency > period (7 Hz/0.5 s, 33.3/0.1, 10/0.25, 20/1.0, 3/0.7) equal an independent
  simulation of the rule; result = start + latency exactly.
- In flight with a user controller returning its call number: every command reaches the actuator at exactly start + latency
  (max deviation 0.0 for (10 Hz, 0), (10, 0.25), (7, 0.5), (4, 0.9)); controller spacing >= latency or period; first start 3.2 =
  burnout. The controller gets an estimate of its start time only.
- No truth to the controller: flight A (readings recorded) and flight B (7 % heavier rocket and a 30 m/s wind, apogee 720 m instead
  of 1968 m) with the sensing replaced by A's recorded readings: all 161 controller inputs identical bit for bit. With the real
  sensing of B they differ by 918 m. So the controller output depends on the readings only.
- Note N1: the loop ends at the first estimated speed <= 0 and then sends command 0 even to a user's controller (the user does not
  see it). The extra command arrives at its start + latency (19.3 s, 19.65 s ...). Documented in `control_loop.py`; mention it in
  `scenario_control.py` docstring too (see check 8).

### 6a-c. Air brake: models, force, table, rate limit (PASS)

Fixed extension 1 from burnout, vertical still air, force from the log `actuator_force` against own `q S_ref dC_D` (own ISA):

| model | apogee (free 2084.24) | max abs error force | largest force |
|---|---|---|---|
| constant (dC 0.30) | 1844.91 | 0 N | 67.9 N |
| linearized (demo table) | 1785.32 | 1.4e-14 N | 99.5 N |
| increment-table (own 3x3 table) | 1811.88 | 0 N | 91.4 N |
| table (C_D(M, ext), ext 0 slice = body table) | 1726.57 | 1.5e-8 N | 112.4 N |

- Sign: the brake force opposes the velocity (apogee falls in all four).
- Table minus closed table: body table = ext 0 slice + `table` brake pre-commanded to ext 1 (user actuator, no loop) against the
  body table replaced by the ext 1 slice (same Mach nodes): apogee 1605.639063 in both, difference 9e-13 m, state difference
  2e-12. So body + increment gives exactly the full table.
- Rate limit 2/s, command 1 at 3.2 s: extension 0.4 / 0.6 / 1.0 at 3.4 / 3.5 / 3.7 s; max deviation from min(2(t-3.2),1): 4e-15.

### 6d-f. Target-apogee control: wind, tilt, wrong model, noise, delay (PASS with findings F1, F3)

Error = apogee_agl - target (m), 20 Hz, step 0.05, brake `linearized`, `max_rate` 2/s, target = free apogee minus 60 / 150 m (fully
open brake gives about -280 m). "Noisy" = accelerometer noise 1.0 m/s^2 + bias_std 0.5, barometer 30 Pa.

| case | ideal sensors | noisy, seeds 2026 / 1-4 mean |
|---|---|---|
| vertical, still, -60 / -150 m | -0.06 / -0.01 | +2.1 / -0.7 ; +3.2 / +0.6 (single seeds -2.4..+3.2) |
| 85 deg rail, demo wind, -60 / -150 m | -4.44 / -2.40 | +7.8 / +5.0 ; +9.1 / +7.8 (all four seeds > 0) |
| 80 deg rail, demo wind, -60 / -150 m | -11.90 / -6.59 | +12.7 / +10.0 ; +13.6 / +13.9 (all four seeds > 0) |

- F1 follows through: the filter's tilt error (check 4) costs an apogee error of -4..-12 m (ideal sensors) and a systematic +5..+14 m
  (noisy, always above the target) in tilted flights with wind; zero in vertical flights. A vertical, windless flight reaches the
  target to 0.06 m ideal and about +-2 m noisy: the loop itself is right.
- Controller model 10 % wrong in drag (the controller's `C_D(M, ext)` times 0.9 / 1.1; vertical, target = free - 120 m): ideal -0.97 /
  +4.99 m; noisy -0.20 / +6.10 m; correct model 0.00 / +2.83. 85 deg with wind (target 1848.5): ideal -9.33 / -0.95, noisy +6.07 / +11.91.
  A 10 % drag error costs 1-5 m of 120 m of braking: the closed loop corrects it, as claimed. (The sign is as expected: more assumed
  drag opens the brake less than needed -> too high.)
- Delay (the extra request): vertical still, ideal sensors, 10 Hz controller, latency 0 / 0.5 / 1.0 s, error in m, `plain | StartAhead`
  (fully open brake alone gives 1803.2 m; below that nothing can reach the target):

| max_rate | target | lat 0 | lat 0.5 plain | lat 0.5 ahead | lat 1.0 plain | lat 1.0 ahead |
|---|---|---|---|---|---|---|
| 2 /s | 1800 (unreachable) | +16.4 | +45.6 | +40.4 | +80.0 | +67.8 |
| 2 /s | 1850 | +2.2 | +15.9 | +9.7 | +44.9 | +27.6 |
| 2 /s | 1900 | 0.0 | +3.3 | +0.6 | +19.7 | +5.1 |
| 2 /s | 1975 | 0.0 | +0.02 | +0.01 | +3.8 | -0.04 |
| 0.5 /s | 1800 (unreachable) | +50.0 | +79.0 | +79.0 | +104.8 | +104.8 |
| 0.5 /s | 1850 | +7.8 | +29.7 | +29.1 | +58.8 | +55.4 |
| 0.5 /s | 1900 | 0.0 | +5.2 | +2.2 | +26.6 | +14.5 |
| 0.5 /s | 1975 | -0.02 | -0.02 | 0.0 | +5.1 | -0.09 |

  A latency of 0.5 s clearly matters when the target needs most of the brake (1850: 2.2 m -> 15.9 m, 7 x worse); the notes' claim "the
  delay matters little" holds only for gentle targets. `StartAhead` removes 40-90 % of the loss (1900: 3.3 -> 0.6, 19.7 -> 5.1; 1850:
  15.9 -> 9.7) in every reachable case and never makes it worse. It does not help when the brake is already saturated (target at/below
  what the brake can do; max_rate 0.5 with 1800/1850: 0-2 m gain): the controller then asks for full opening both ways.
- F3 (minor, design): the controller model ignores the brake's rate limit (documented in `target_apogee.py`); with max_rate 0.5 the
  error at lat 0 is already +7.8 m (1850). Accepted limit, worth a line in the report.

### 7. Reaction wheels (PASS; two notes)

Own model (derived from the Euler equation of body + wheels: `I_b w' = M - w x (I_b w + A h) - A tau`, `h' = tau`, motor limits and
5 % fade-out written from the docstring), integrated with DOP853 (rtol 1e-12) with the same held-per-grid-point command law, against
`run_rotation`. Skew pyramids of 3 and 4 wheels at 35 deg, 10 s, PD damping plus a sinusoidal torque, wheel friction 2e-5:

| wheels | dt | max abs dq | max abs d omega (rad/s) | max abs dh (N m s) |
|---|---|---|---|---|
| 3 | 0.05 / 0.01 | 1.0e-5 / 2.9e-7 | 2.1e-4 / 8.1e-6 | 1.4e-5 / 4.7e-7 |
| 4 | 0.05 / 0.01 | 8.9e-6 / 2.5e-7 | 1.9e-4 / 8.7e-6 | 1.1e-5 / 5.0e-7 |

(the wheels run to 497.6 of 500 rad/s here, inside the fade-out zone, which makes the order of convergence about 2, not 4). A
saturating run (4 wheels, torque 0.02 N m, 300 rad/s, 60 s, strong command): own ivp agrees to 4.5e-8 rad/s and 2.9e-10 N m s.

- Momentum in NED (`momentum_ned`): drift 5.8e-9 (with friction, internal) and 6.4e-9 (without) from |H| = 2.63 over 60 s. PASS.
- Saturation: the speed limit is soft in a turning body: peak |Omega|/Omega_max = 1.0003 (no friction, strongly commanded, body
  rate 0.7 rad/s). The wheel speed is relative to the body, so a body rotation about the wheel axis moves it past the limit by up to
  |a . d omega|. Note N2 (minor, doc): "speed limit" is not a hard bound in `reaction_wheel.py`.
- Large step: `max_step` 0.25 s for the pyramid: dt 0.3 and 0.25 refused (`ConfigError: the step must be below 0.25 s for this
  actuator`), 0.2499 accepted.
- Gyro in the loop: controller input minus truth has mean (0.098, 0.101, 0.101) and std (0.050, 0.050, 0.051) for a gyro bias 0.1 and
  noise 0.05: the controller sees the measurement, not the truth.
- Wheel in the point-mass flight: refused, `ConfigError: the point mass cannot turn: an actuator that makes a moment needs the
  rotation run`.

### 8. The user's route: own controller and own actuator (PASS, with defects D1, D3 and usability notes)

Written from the docstrings only (`scenario_control.py`, `actuators/interface.py`): a `Spoiler` class (extra drag proportional to a
0..1 command) and a plain function as controller, `law = "open-loop"`, nothing else in the scenario:
`run_flight_from_scenario(scenario, registry, controller=my_law, actuator=Spoiler())` works first time (apogee 1812.9 m, 153 controller
calls, `actuator_force`, `control_command`, `estimated_*` in the log). A scenario route twice gives bit-identical flights.

Things that were confusing or went wrong:

- D1 (major): reusing one `AirbrakeActuator` (the library's own class) in a second flight gives garbage, silently apart from numpy
  warnings. `HeldCommand` keeps the time of the last command of flight 1 (19.3 s, or 12 s in the test); in flight 2 the clock starts at
  0, the elapsed time is negative, `RateLimited.position` then clips with `min > max` and returns a negative extension: -22.8 at t=0,
  -16.2 at t=3.3, brake force pushes the rocket (state difference 9e9 m, log of zero pressure warnings). Reproduction: build the
  brake with `build_airbrake_drag`, `AirbrakeActuator(brake, S, 2.0, 1.0)`, call `run_flight_from_scenario(scenario, registry,
  controller=..., actuator=act)` twice (xfail test `test_an_airbrake_actuator_reused_in_a_second_flight_starts_closed`). Expected: a
  clear error ("actuator was used in another flight") or a reset at the start of a flight; at least `extension()` must stay in [0, 1].
  A user sweeping a parameter in a loop with one `actuator=` object hits this at once.
- `FlightControl` reused for a second flight (via `run_flight`): `numpy.linalg.LinAlgError: Singular matrix` (the filter, the
  scheduler and `_ended` keep the first flight's state). An error, but not a readable one: D4 (minor).
- Own controller only or own actuator only with `law = "open-loop"`: clear `ConfigError` ("needs an [airbrake] block (or an actuator
  of your own)" / "... a controller of your own"). Good.
- Actuator that returns a force of shape (3,) instead of (1, 3): `IndexError: invalid index to scalar variable.` from
  `FlightControl.force` (`norm(force)[0]`), no hint which object is wrong (M4). Actuator with `loads(vehicle)` as in section J of the
  architecture document gives `TypeError: loads() takes 2 positional arguments but 3 were given` (the code takes `(vehicle, state)`;
  the architecture text is stale there). `moment=None` is accepted silently. A command value of 5.0 reaches the user's actuator
  unclipped (the library brake clips to its limits; a user actuator must do it itself: say so in the docstring).
- Controller returns `None`: ignored silently (the loop uses `None` as "no command"), the flight is the uncontrolled one (apogee
  2084.24): a forgotten `return` is invisible (M3). Returns NaN: `StepFailure: FixedStepRK4: non-finite state at t=3.25` (the cause is
  not named). Returns a 1-element array: `TypeError: only 0-dimensional arrays can be converted to Python scalars`. Raises: the
  exception comes through unchanged. A controller written for `law = "airbrake-fixed"`-less scenarios has no way to learn the
  command the loop sends at the end (see N1).
- `FlightControl` example in the `control_loop.py` module docstring, `FlightControl(my_controller, my_actuator, force, sensing, spec,
  start_time=3.0)`, cannot run: the signature also requires the keyword `assumed_elevation` (M5, docs).
- A rotation-run user: `run_rotation(inertia, ...)` wants the body inertia WITHOUT the wheel spin inertia (`actuator.body_inertia(cad)`);
  its docstring says only "the body's (3,3) inertia". Passing the CAD value runs silently with a wrong physics (M6, docs). The
  controller gets `(t, rate)` only: no attitude and no wheel speeds, so pointing control or momentum dumping cannot be written without
  patching the run (usability note N3).

### 9. Monte Carlo with control (PASS)

Demo scenario (the dispersion block of the demo) + `airbrake-target-apogee` (target 1850 dispersed by normal(1850, 20)), noisy sensors
(accelerometer 0.5 / bias_std 0.3, barometer 8 Pa), 20 Hz, 60 s, 12 samples: no failed samples, sample seeds distinct (the run seed
is a child of the sample stream), sensor noise therefore differs per sample, workers 1 vs 2 and a repeat run bit-identical. Apogee minus
its own target: +1.0..+1.9 m in 10 samples, +7.9 in one; in two samples the free apogee is already below the target (error -20.1 / -43.1
= free apogee - target, the brake stays shut, correct). Without control the apogee spread is 104.9 m (std); the controlled samples
that could be controlled spread ~3 m. `landing_range` / `flight_time` are NaN for a 60 s run (not landed): the existing behaviour.
Nothing silently wrong: the control state is built per sample inside `run_flight_from_scenario`, so D1 does not apply.

### 10. Messages and readability

Bad scenarios (45 cases, script `c10_errors.py`): all of the following are refused with a readable `ConfigError`/`ModelError`
that names the field: unknown law, law without [airbrake] or gain, latency < 0 / NaN, rates <= 0, `start_ahead` with a fixed law,
`sensor` plus law, `integration.control_sample_rate_hz` different from the controller's (the message says what to do), max_rate 0 /
NaN, max_extension > 1, wrong table length / axes, a decreasing brake drag with the target law, an atmosphere without speed of sound,
negative friction, `reference_pressure` <= 0, bad `propellant_use`, `duration` 0 / inf, two members with a loop, planar dynamics.
Old scenarios: the demo (control `open-loop`, `control.sensor = ideal`) runs and equals cb5d8fc except for check 1; a scenario with
no `[control]` block or without `sample_rate_hz` is still refused (as before, "Field required"). The full suite is green (section 11).

Findings:

- D2 (minor, silent): `gains.start_time = 0` switches the control off without a word (the first controller start sees an estimated
  speed of 0 and ends the loop for good: apogee 2084.2 = free). Likewise `start_time` beyond the flight is silent (acceptable).
  `start_time = -3` gives "t_grid lacks times of the control loop: build it with make_step_grid(...)", unrelated to the cause (D3).
  Suggest: reject `start_time < 0` in `ControlSpec`, and warn or refuse when the controller starts with an estimated speed <= 0.
- M7 (minor, policy): unknown keys are ignored everywhere (`ConfigModel` default): `accelerometer = {noise = 1.0}` instead of
  `noise_std` runs with an ideal accelerometer; `slop` for an optional key of a brake table is ignored. Consider `extra="forbid"` for the
  new blocks (`[control]`, sensors, `[airbrake]`).
- `gains.extension = 5.0` or `-1` for `airbrake-fixed` is accepted and clipped by the brake (apogee same as 1.0 / 0): fine, but not
  mentioned in the docstring. `target_apogee = -50` runs (brake fully open).
- N4 (docs): `[control].sample_rate_hz` (starts per second) vs `[control.barometer].sample_rate_hz` (default: controller's rate) vs
  `integration.control_sample_rate_hz` (must equal the first or be absent): three names for related things; the error message for the
  third is good, the key could be dropped.
- Readability, where a student stumbles:
  1. three similar constants with different values: `SAME_INSTANT_S = 1e-9` (`control/tasks.py`), `SAME_INSTANT_S = 1e-11`
     (`simulations/march.py`), `SAME_POINT_S = 1e-9` (`numerics/grid.py`), plus `JUMP_GAP_S = 1e-12`. Which one means what is only
     in comments; the same name with two values is the trap.
  2. `FlightControl.force` finds "the first stage of a step" by `self._log[-1]["t"] == t` (float equality) and writes into the log row
     of `before_step`: it works because `march` passes the same float, but nothing says so, and it is the reason for M2.
  3. `_Estimator.accelerometer` / `.barometer` / `.estimate` / `.latest` / `_advance`: the filter is advanced from three places with
     a held acceleration; the rule is in the class docstring but it is the hardest 30 lines of the loop.
  4. `StepStart.acceleration` is a closure that evaluates the flight's RHS again (the "true dv/dt"); a one-line comment in
     `VerticalSensing.accelerometer` saying that the sensor is fed the truth through it would help.
  5. `FlightControl.__init__` takes eight arguments (two must be built by hand: `force`, `sensing`); only the scenario route is
     practical, which the docs should say.
  6. `control_loop.py` uses `self._now` as a hidden "current step" for the task lambdas (`lambda t: sensing.accelerometer(self._start())`):
     the `t` the scheduler passes is ignored; `StepStart.t` (3.2 + 1e-12 at the burnout jump) is what the sensor sees.

### 11. Suites

- `pytest` (default selection, whole tree, one run, no other pytest was running): 1288 passed, 6 skipped, 419 s.
- `ruff check .`: clean. `ruff format --check .`: 270 files formatted. `mypy`: only the known `barrowman.py:96` error.
- Added `tests/unit/simulations/test_qa_control.py`: 25 passed + 2 strict xfails (D1, D2). It adds 7 s.

## Defect list

| ID | Severity | Where | Summary |
|---|---|---|---|
| F1 | major (design) | `control_loop._Estimator`, `estimation/vertical.py` | filter assumes the rail elevation for the whole climb; with wind the axis tilts to 74 deg at burnout (85 deg rail) and the speed error is 1.5 m/s rms (3.1 max), 8 sigma. Apogee error: -4..-12 m ideal, +5..+14 m noisy (always high). Needs a decision (attitude input vs documented limit). |
| D1 | major | `control/held.py`, `models/actuation/rate_limited.py`, `actuators/airbrake.py` | `AirbrakeActuator` reused in a second flight: extension -22.8 at t=0, garbage flight. Repro in section 8 and the xfail test. |
| D2 | minor | `control_loop._compute` | `gains.start_time = 0` silently disables the control; |
| D3 | minor | `scenario_control` / `flight._check_control_fits` | `start_time < 0` gives an unrelated "t_grid lacks times" error. |
| D4 | minor | `FlightControl` | reuse for a second flight: `LinAlgError: Singular matrix`; add a guard. |
| M1 | minor | `march.py:208` | `rail_exit_speed` 0.0 for a rocket that never left the rail. |
| M2 | minor (log) | `FlightControl.histories` | log row at the burnout grid point is one step stale (estimated height 458.8 vs 470.6 m at t = 3.2). |
| F2 | minor | `_Estimator`, `pressure_height.height_std` | baro `noise_std = 0` gives sigma_h = 0.000 (overconfident); no floor like the accelerometer's. |
| M3 | minor | `FlightControl._send` | controller returning `None` is a silent "no command". |
| M4 | minor | `FlightControl.force` | a force of shape (3,) gives `IndexError: invalid index to scalar variable.` |
| M5 | minor (docs) | `control_loop.py` docstring | `FlightControl(...)` example lacks the required `assumed_elevation`. |
| M6 | minor (docs) | `rotation.run_rotation` | `inertia` must be the body inertia without wheel spin inertia (`body_inertia`), not said in the docstring. |
| M7 | minor (policy) | `ConfigModel` | unknown keys silently ignored (`noise` instead of `noise_std`). |
| N1-N4 | notes | docs | end-of-loop command 0 also reaches a user's actuator; wheel speed limit is soft (1.0003); controller of the rotation run sees no attitude; three similar sample-rate keys. |
| F3 | accepted limit | `target_apogee` | the controller ignores the brake's rate limit: +7.8 m at max_rate 0.5, target 1850, latency 0. |

Not defects, checked: (a) the axial accelerometer bias as a vertical bias (no sin(elevation)) changes the estimate by < 1e-3 m
and < 1e-3 m/s at 80 and 85 deg: do not fix; (b) delay: see 6d-f, StartAhead helps clearly (plain 15.9 m -> 9.7 m at 0.5 s latency and
target 1850; 19.7 -> 5.1 m at 1.0 s and 1900).


## Recheck of the fixes

Branch wt/control, tip 1a7681d (parent 823e979). Own scripts (scratch folder `recheck/`), reference = `git archive 823e979 src`.
Only targeted modules were run: `tests/test_model_docs.py`, `test_control_fixes.py`, `test_qa_control.py`: 64 passed. The full suite
was not repeated (the developer's run: 1332 passed).

### 1. Uncontrolled and controlled flights against 823e979

Compared `y`, `t`, every `aux` series, metrics, apogee, events, landings with `array_equal` (bitwise).

| Scenario | Result |
|---|---|
| demo rocket (85 deg rail, wind profile, two parachutes, step 0.05) | bitwise equal |
| vertical, no wind, step 0.02, no dispersion | bitwise equal |
| 78 deg rail, heavier (10.5 kg), strong wind, 200 s | bitwise equal |
| one parachute at apogee, step 0.1 | bitwise equal |
| Monte Carlo, 4 samples: demo, vertical fine, one parachute, controlled (target apogee, wind) | metrics and inputs bitwise equal for the first three; controlled one differs (see F2 below) |
| controlled, `airbrake-fixed` 0.7, ideal sensors | `y`, `t`, apogee bitwise equal; only the log row at t = 3.2 differs (M2) |
| controlled, target apogee 1900, wind, ideal sensors | apogee differs by 1.88 m (and 1.89 m in the Monte Carlo): the F2 floor, see below |
| controlled, target 1900, noisy sensors, latency 0.3, StartAhead, vertical | `y`, `t`, apogee bitwise equal; only the t = 3.2 log row differs |

Attribution, checked: with `MIN_HEIGHT_STD` set to 0 in the new code the two ideal-sensor controlled flights and the controlled
Monte Carlo become bitwise equal to 823e979 in `y`, `t`, apogee, metrics. Only ONE log row (t = 3.2, the burnout sample) differs in
`control_command`, `estimated_height`, `estimated_speed`, `actuator_force`, `airbrake_extension`: that is M2 (the row was a step stale).
So the only behaviour change of the physics is F2: with an ideal barometer the filter now trusts the height less (sigma 0.1 m, was 0),
and a controlled flight with ideal sensors moves by up to about 1.9 m of apogee. Noisy-sensor flights are unchanged. It is the
intended effect of F2, but the user should know that old controlled results with ideal sensors shift by this much.

### 2. Original defects reproduced with own script (old code vs new code)

| ID | 823e979 | now |
|---|---|---|
| D1 | second flight: extension min -22.8 | min 0.0, max 1.0; two flights equal. FIXED |
| D2 | `start_time = 0`: apogee 2084.2 (free), no control | apogee 1950.0 (target 1950). FIXED |
| D3 | -1: "t_grid lacks times"; NaN: `ValueError: cannot convert float NaN to integer` | both: `ConfigError ... gains.start_time must be a number >= 0 (s), got -1.0 / nan`. FIXED |
| D4 | `LinAlgError: Singular matrix` | `ConfigError: a FlightControl serves one flight ... Build a new one`. FIXED |
| M1 | `rail_exit_speed` 82.5 for a rocket held on a 5000 m rail | metric absent. FIXED |
| M2 | stale row | only the burnout row differed, now correct (section 1). FIXED |
| M3 | `None` silently accepted | `ConfigError: the controller returned None ... (a missing return?)`. FIXED |
| M4 | `IndexError: invalid index to scalar variable.` | `ModelError: the force of the actuator has shape (3,), the flight needs shape (1, 3) ...`. FIXED |
| M7 | `noise`, `max_rat`, `latency_s`, gain typo, drag param typo all silent | each refused with the key named and the allowed ones listed; the drag param typo is refused when the flight is built (message ends with "allowed parameters: ['alpha', 'mach', 'slope']"), not by `Scenario.validate`. FIXED (see R4) |
| F2 | min sigma_h fed to the filter 0.0000 | 0.1000. FIXED |

### 3. The user's route: own `MyBrake` through `run_flight_from_scenario(..., controller=..., actuator=...)`

Own stateless actuator (no `reset`), the same with `reset`, own controller, apogee 1915.5 m in the reference code.

| Case | 823e979 | now |
|---|---|---|
| `MyBrake` without `reset()` | ran | `AttributeError: 'MyBrake' object has no attribute 'reset'` (raised inside `FlightControl.__init__`) |
| `MyBrake` with `reset()`; the same object used twice | ran | ran, both flights 1915.5 m |
| `loads(...).moment = None` | ran silently | ran silently (point mass ignores the moment); accepted |
| controller returns NaN | `StepFailure: FixedStepRK4: non-finite state at t=3.25` | the same |
| controller returns `np.float64` | ran | ran |

Judgement:
- R1 (minor, but it is the user's own route): the missing `reset()` is a bare `AttributeError`. It does name the class and the method, but
  it does not say why the loop needs it, and it breaks an actuator that worked before and has no memory at all. The expectation (a
  readable message naming the method, or no need for it when there is no memory) is only half met. Suggest: in `FlightControl.__init__`
  and `run_rotation`, take `getattr(actuator, "reset", None)`; if missing raise `ConfigError("the actuator MyBrake has no reset(): the loop calls it at the start of a flight; an actuator with nothing to forget can write `def reset(self): pass`")`. Not a blocker: the docstrings
  of `Actuator` and `scenario_control.py` state the requirement.
- R2 (minor, known, left by the developer): a NaN command ends as `StepFailure: non-finite state`, which does not say the command was NaN.
  `moment=None` is accepted silently; harmless for the point mass.

### 4. Unknown-key refusal against valid scenarios

- `examples/demo_rocket.toml` and `tests/data/demo_rocket.toml` validate. `tests/data/openrocket_aero/vehicles.toml` is a vehicle table, not a scenario.
- The control blocks documented in `architecture-control.md` and `flight-control-notes.md` (all keys: `latency`, `start_ahead`, `gains` with
  `target_apogee` and `start_time`, `[control.barometer]` with `noise_std` and `sample_rate_hz`, `[control.accelerometer]` with `noise_std` and
  `bias_std`, `[airbrake]` with `max_rate`, `max_extension`, `drag`) validate and fly (apogee 1952.5 m); the result `config_echo` validates again.
- An open-loop scenario with `sensor`, `actuator_limits` and a free `gains` (`kp`) is still accepted.
- Monte Carlo with dispersions on `control.gains.target_apogee`, `airbrake.max_rate`, `control.barometer.noise_std`: 3 of 3 samples fly;
  `monte_carlo_sample` output validates.
- R4 (minor, scope): the refusal covers `[control]`, its sensors, `[airbrake]` and its drag selection only; a typo elsewhere
  (`rocket.dry_mas`) is still accepted silently. This is the stated scope of the fix (flag off by default), listed here so it is not forgotten.

### 5. LaTeX diff (7 files, 36 lines added, 32 removed)

- Every `\ref`/`\eqref` (123 distinct) has a `\label` (210 labels, no duplicates); the new label `eq:thrust:pressure-correction` is unique.
- Braces balanced and `\begin`/`\end` paired in all seven changed files. LaTeX was not compiled (as the developer said): checked by script and reading.
- Numbers agree with this report: 74 deg at burnout, 1.5 / 3.1 m/s against 0.2, apogee error -4 to -12 m (ideal) and +5 to +14 m (noisy), still air
  0.2 to 0.4 m/s (0.17 at 85, 0.36 at 80 deg), delay 2.2 / 15.9 / 9.7 m at target 1850, 0.02 m at 1975, slow brake +7.8 m, wheel speed 1.0003, "40 to 90 percent"
  for StartAhead (this report: 40-90 %).
- Remaining `\notsim` in the changed files are real "not simulated/not coded" cases (`eq:control:plan`, wheels in the separate rotation run).
  Every `eq:` label except `eq:control:plan` has an `Implements:` line in the code. `tests/test_model_docs.py` passes.
- Text is plain and correct. One nit: "a start on the pad, with the speed still zero" assumes the reader knows D2; fine.

### Verdict of the recheck

Fit to merge. No blocker, no major. All original defects D1-D4, M1-M4, M7, F2 are gone; uncontrolled flights are bitwise equal to 823e979;
controlled flights differ only by the F2 floor (ideal sensors, up to about 1.9 m of apogee) and the one corrected log row.

Remaining: R1 minor (bare AttributeError for an own actuator without `reset()`, recommended small fix before the user tries it), R2 minor
(NaN command message; known), R4 minor (typo refusal only in control/airbrake blocks), F1 and F3 as before (design decision and accepted limit).
