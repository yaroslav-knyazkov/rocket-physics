## Кратко (RU)

- Исследование согласованности EKF (DE-E5), N = 100 полётов на случай: точка, planar, 6DOF, 6DOF с боковым ветром, потеря GPS на
  участке работы двигателя, ошибка статического порта барометра. NEES/NIS по фазам, сходимость смещений.
- 95 %-границы chi^2 для ANEES на степень свободы при N = 100 (300 степеней): **0.846 - 1.166**.
- **Тюнинг EKF (этот прогон) нашёл три реальных дефекта, а не «мало шума»:** (1) шаг strapdown вращал удельную силу
  ориентацией начала шага (отставание на полшага; ошибка скорости 0.03 м/с при вращении 3 рад/с на снижении) - теперь
  ориентация середины шага; (2) начальная ковариация выставки на площадке была диагональной, хотя ошибка наклона и есть
  смещение акселерометра (корреляция ~1) - теперь блок ориентация-смещение берётся из отклика TRIAD; (3) опорное давление
  площадки (среднее 100 отсчётов) даёт постоянную ошибку высоты, которой в 15-состоянном фильтре нет - теперь состояние
  смещения барометра включено по умолчанию, когда барометр установлен. Процессный шум не менялся (q_scale = 1): ×10 по углу
  почти ничего не давал.
- Результат (planar = 6DOF): положение 0.85 / 1.05 / 1.08, скорость 0.74 / 0.91 / 1.08, ориентация 0.95 / 1.04 / 1.00
  (работа двигателя / выбег / снижение), было 0.96 / 1.20 / 1.27, 0.70 / 1.00 / 1.79, 1.29 / 1.67 / 1.40. Все фазы в границах,
  кроме скорости на работе двигателя (0.74, консервативно: априорная неопределённость площадки 0.05 м/с больше реальной
  ошибки идеально выставленной стартовой точки; безопасная сторона, не трогали).
- NIS 0.94-1.02, смещения сходятся. Потеря GPS: консервативно в слепой фазе, после возвращения в границах. Ошибка порта
  барометра по-прежнему не ловится (NIS 49-117, NEES положения до 8.3; ожидаемо, неучтённая ошибка).
- Время прогона 22.7 мин (4 процесса, рядом шёл чужой прогон).

---

# EKF consistency study (DE-E5)

Source: `tests/validation/test_ekf_consistency.py` (marker `validation`), tables in `temporary/ekf_consistency_<case>.md`,
notes in `dev/docs/de-e5-notes.md` and `dev/docs/ekf-tune-notes.md`. Spec: `architecture-dof-ekf.md` §13.5.

**Run of record: N = 100 flights per case** (`EKF_STUDY_RUNS=100 EKF_STUDY_WORKERS=4`, 7 tests passed in 1363 s = 22.7 min on this
machine with another test run alongside, seeds 1000-1099), **after the EKF tuning of this round** (§6, items 3-5). *Previous
run* (N = 100, before the tuning): planar/6DOF position 0.96 / 1.20 / 1.27, velocity 0.70 / 1.00 / 1.79, attitude
1.29 / 1.67 / 1.40 for burn / coast / descent; point-mass velocity on descent 1.23. Before that N = 6 (95 % band 0.46-1.75, too wide
to show any of it).

## 1. Method

- Scenario: the demo rocket (T/W 1.85, apogee 59 m above the pad at 4.4 s, ground impact at about 7.9 s), ISA atmosphere, all
  sensors with noise on (IMU 100 Hz, baro 50 Hz, GPS 10 Hz with 0.05 s latency and replay, magnetometer 20 Hz; numbers are
  the TEST-ONLY set of `test_avionics.py`), default filter tuning.
- Cases (100 flights each, seeds 1000-1099): `point`, `planar`, `6dof`, `6dof-crosswind` (4 m/s from North, rail azimuth East:
  an out-of-plane wind), `gps-loss` (planar, GPS loses its fix above 1.5 g of specific force, reacquire 0.5 s: the demo motor
  gives 1.85 g during the burn, a real receiver would do this above 4 g on a stronger motor), `baro-port-error` (planar,
  static-port error `c_p(M)` = 0 below Mach 0.03, 0.1 above 0.06).
- The flight is deterministic (no wind dispersion); only the sensor noise depends on the seed. IMU samples therefore line up
  across seeds, and the **ensemble NEES** (Bar-Shalom, Li, Kirubarajan 2001) is taken at every sample: the mean over the
  flights of `e^T P^-1 e`. The log stores the 1-sigma of each error-state component, not the full covariance, so the NEES
  is the **diagonal** one: `sum_i (e_i / sigma_i)^2` over the three components of position, velocity, attitude. Its
  expectation is 3 for honest errors (each component's marginal variance is its own `P_ii`, whatever the correlations: a
  diagonal NEES is a check of the marginal spreads, and blind to a wrong cross-covariance, see §6 item 4). Tables give it **per
  degree of freedom** (1.0 = consistent), averaged over the samples of the phase. Attitude error: body-frame rotation vector
  `log(q_est^-1 q_truth)`.
- **95 % bounds.** The ensemble NEES of one sample times N is chi-square with 3N degrees of freedom. For N = 100 (300 dof) the
  two-sided 95 % interval of NEES per dof is **[0.846, 1.166]** (N = 6: [0.457, 1.751]). A phase mean outside it is a real
  deviation (the averaging over correlated samples does not widen the bound, only shrink the sampling noise; the mean is
  compared to the single-sample interval, which is the conservative reading). "in band" = the share of samples inside the
  interval, expected 0.95 with independent samples; the samples are correlated in time, so it is a rough guide.
- NIS: the innovation statistic the filter logs at each update, per sensor, divided by its degrees of freedom (baro 1, GPS
  position 3, GPS velocity 3, magnetometer 3); "in 95 %" is the share inside one chi-square(dof) 95 % interval.
- Phases: pad = before the liftoff the filter declared (3 samples, the demo motor ignites at t = 0: not informative), burn =
  to burnout (2 s, including the rail), coast = to apogee, descent = to ground impact (ballistic).
- Biases: the true bias is the mean of `reading - truth` over the flight; error after = estimate at the end.
- Tuning discipline: the fixes of §6 were found and measured on seeds 5000-5099 (planar, N = 24 and N = 100); the run of
  record uses seeds 1000-1099, which the tuning never saw. No value was fitted to the study (`q_scale` is unchanged).

## 2. Results, planar and 6DOF (identical to two digits), point, crosswind

NEES per dof, band [0.846, 1.166]. Marks: ok = inside, HIGH = above (filter optimistic), LOW = below (filter conservative).
"Before" is the previous N = 100 run (planar = 6DOF), same seeds.

| group | phase | planar = 6DOF | in band | before | point | 6DOF crosswind | verdict (planar) |
|---|---|---|---|---|---|---|---|
| position | burn | 0.85 | 0.53 | 0.96 | 0.85 | 0.85 | ok (lower edge) |
| position | coast | 1.05 | 1.00 | 1.20 | 1.05 | 1.05 | ok (was HIGH) |
| position | descent | 1.08 | 0.99 | 1.27 | 1.08 | 1.10 | ok (was HIGH) |
| velocity | burn | 0.74 | 0.57 | 0.70 | 0.74 | 0.74 | LOW |
| velocity | coast | 0.91 | 0.70 | 1.00 | 0.91 | 0.91 | ok |
| velocity | descent | 1.08 | 0.85 | **1.79** | 1.07 | 1.13 | ok (was HIGH; point 1.23 before) |
| attitude | burn | 0.95 | 1.00 | 1.29 | 0.94 | 0.93 | ok (was HIGH) |
| attitude | coast | 1.04 | 1.00 | 1.67 | 1.04 | 1.07 | ok (was HIGH) |
| attitude | descent | 1.00 | 1.00 | 1.40 | 1.05 | 1.07 | ok (was HIGH) |

Pad rows (3 samples, not informative): position 0.20, velocity 0.00, attitude 0.90. Worst single flight (phase mean per dof,
planar): position 2.4 / 4.4 / 3.4, velocity 2.0 / 2.4 / 3.6, attitude 3.4 / 8.7 / 7.8 for burn / coast / descent; with 100
flights some tail is expected (the 95 % bound of one flight's NEES per dof is 0.07-3.1 at 3 dof), the worst ones are 1-3 times that
and none diverged. Crosswind: no worse than the in-plane case (velocity descent 1.13, attitude 1.07 inside or at the band).

**Reading.**

- Position, velocity after the burn and attitude in all phases are consistent. The three rows that were HIGH are fixed by
  the structural changes of §6 (not by more noise); the point mass and the rigid body now agree to two digits, so the
  point-vs-rigid gap of the descent velocity (1.79 vs 1.23) was a strapdown-integration error that only a spinning body shows.
- **Velocity on the burn stays conservative (0.74; was 0.70).** It starts low (0.2 at t = 0.1 s, 0.9 at 0.8 s) and is the
  prior at work: the filter starts with the pad-survey spread (position 1 m, velocity 0.05 m/s) while the study's truth
  starts exactly at the origin at rest, so the real initial error is far smaller than the prior. Safe side, harmless to
  accuracy; the defaults are design values for a real, imperfectly surveyed pad and are not tuned to the study.
- Position on the burn sits on the lower edge (0.85) for the same reason.

| sensor (planar) | burn NIS/dof | coast | descent |
|---|---|---|---|
| baro (1 dof) | 0.97 | 0.99 | 1.02 |
| GPS position (3) | 0.94 | 1.00 | 0.98 |
| GPS velocity (3) | 0.98 | 1.00 | 0.97 |
| magnetometer (3) | 0.99 | 1.00 | 1.01 |

The share of NIS values inside the 95 % interval is 0.94-0.96 for every sensor and phase (pad baro 0.88, 200 updates). Gate
rejections over 100 planar flights (about 50000 baro, 8400 GPS position/velocity each, 16700 magnetometer updates): baro 42,
GPS position 7, GPS velocity 6, magnetometer 19 (about 0.1 % or less).

## 3. Biases (planar, N = 100)

| bias | initial error (rms) | final error | final sigma | final z rms |
|---|---|---|---|---|
| accel x (along the axis) | 1.6e-2 | 4.6e-3 | 4.9e-3 | 0.95 |
| accel y | 1.9e-2 | 5.7e-3 | 5.0e-3 | 1.15 |
| accel z | 1.9e-2 | 7.1e-3 | 7.0e-3 | 1.02 |
| gyro x/y/z | 1.7e-4 / 1.6e-4 / 1.6e-4 | 1.6e-4 / 1.3e-4 / 1.4e-4 | 1.4e-4 / 1.3e-4 / 1.3e-4 | 1.12 / 1.01 / 1.06 |

All three accelerometer biases converge by a factor 2.5-4 (barometer and GPS observe them through the motion) and the filter's
sigma tracks the real error (z rms 0.95-1.15). The gyro bias barely moves in 8 s (the pad alignment already puts it at its
sigma); the filter keeps the sigma honest to within ~12 %.

## 4. GPS loss during the burn (planar)

The receiver loses its fix from t = 0 to burnout + 0.5 s (2100 fixes skipped over 100 flights). NEES per dof, burn / coast /
descent: position 0.32 / 0.84 / 0.98, velocity 0.29 / 0.80 / 1.05, attitude 0.94 / 0.92 / 0.95. In the blind phase the position
and velocity covariance grows and the filter is conservative (0.32 and 0.29 are far below the band): it reports honestly that it
knows less. On coast, while the filter takes the fixes back, position (0.84) and velocity (0.80) are still a little under the
lower bound and are back in the clean case's band on descent; attitude is consistent throughout (before: 1.23 / 1.60 / 1.34).
The returning fixes are accepted (gate rejections: GPS position 5, GPS velocity 5, over 100 flights). The loss costs
accuracy only in the covariance: the lateral state barely moves on a vertical rail. A harder test (a stronger motor on a tilted
rail with a crosswind: real horizontal drift during the blind phase) is left to a scenario with more thrust.

## 5. Barometer port error (planar)

An unmodelled static-port error `c_p q` with `c_p = 0.1` from Mach 0.06 (about 30 m/s on this rocket; 55 Pa, 4.6 m). Expected
to fail (unmodelled), reported for the record:

| quantity | clean | port error |
|---|---|---|
| baro NIS/dof, burn / coast / descent | 0.97 / 0.99 / 1.02 | 117 / 49 / 99 |
| baro NIS in the 95 % interval | 0.95 | 0.43 / 0.55 / 0.42 |
| baro updates rejected by the gate (of ~50000) | 42 | 19384 |
| position NEES/dof, burn / coast / descent | 0.85 / 1.05 / 1.08 | 1.8 / 6.8 / 8.3 |
| velocity NEES/dof, burn / coast / descent | 0.74 / 0.91 / 1.08 | 0.90 / 1.7 / 5.0 |
| attitude NEES/dof, descent | 1.00 | 2.2 |
| accel z bias z rms | 1.02 | 2.3 |

The innovations show the error at once (NIS two orders over expectation), the gate throws away 39 % of the readings that cannot
be explained and GPS carries the height, but the position is no longer consistent (NEES 7-8): the filter trusts the readings that
pass the gate and absorbs the port error into the accelerometer-z bias (z rms 2.3). The barometer-bias state is now on by default
(§6 item 5); it absorbs a constant or slowly varying part, but a transonic error that depends on Mach needs a model (the
`port_error` table is the truth side only; there is no filter-side correction). That is the user's decision to make; the option
is reported, not changed.

## 6. Findings fixed during the study

1. **Liftoff threshold** (DE-E4 risk). A fixed 2 g did not fire for T/W 1.85: zero-velocity updates kept pulling the velocity
   to zero for ~0.5 s after ignition. The threshold now follows the specific force measured on the pad
   (`f_pad + max(0.1 f_pad, 6 s_f)`, `[avionics.ekf] liftoff_fraction, liftoff_sigmas`), samples past half way are not used for
   zero-velocity updates, and two baro/GPS rejections on the pad end the pad phase. Liftoff is detected at t = 0.03 s; velocity
   NEES in the first 0.5 s: 18 -> 2.3 (per 3 dof, one seed).
2. **Point-mass velocity NEES after apogee** (27 in the DE-E4 note; 70-140, sum over three components, on a re-run with seed
   42 and the new liftoff rule; 0.85 per dof after the fix at N = 6). The cause was the sensors' truth, not the filter: the point
   mass turns its axis with the air-relative velocity, at 2.3 rad/s near apogee, and the model reports no angular
   acceleration. The IMU truth used `alpha = 0` while the velocity of the IMU point (`v + omega x r`) changed by
   `Delta omega x r`, so the specific force omitted an impulse of 0.2 m/s (IMU 0.5 m from the CG). `Sensing` now differences the
   rate when a model gives a rate and no `alpha`. A rigid body is unchanged (its own `alpha`).
3. **Strapdown integration lagged by half a step** (this round; the rigid-body descent velocity, 1.79 vs 1.23). Diagnosis:
   the demo flight has no canopy (events: rail exit, burnout, apogee, ground impact), so `attitude_released` is not involved;
   the IMU truth is consistent (a noise-free trapezoid strapdown of the logged specific force with the true attitude
   reproduces the true IMU-point velocity to 2e-3 m/s over the flight, the lever-arm and `alpha` terms are right); in a flight
   with **all sensor noise off** the filter's own velocity error reached 0.03 m/s (2.3 sigma) when the body tumbled at 3 rad/s
   on descent. `propagate_nominal` rotated the specific force with the attitude at the *start* of the step, while the body
   turns inside it: a first-order lag (about `dt/2 |omega x a|` per step) that does not average out. Fixed with the attitude
   half way through the step, `R Exp(omega dt / 2) f`, and the matching `F` (`eq:estimation:midpoint-strapdown`); the noise-free
   error is 0.003 m/s, descent velocity NEES 1.79 -> 1.08. Test first: a body turning at 3 rad/s with a constant body-frame
   force flies a circle (`test_a_turning_body_integrates_the_specific_force_at_the_midpoint_attitude`, failed by 0.10 m/s).
4. **Pad covariance had no tilt / accelerometer-bias correlation** (this round; attitude 1.3-1.7). Gyro/attitude process
   noise was not the cause: `q_scale.angle` x1.6 / x3 / x10 moved the coast attitude NEES only 1.94 -> 1.92 / 1.86 / 1.65 (N = 24), and
   `q_scale.gyro_bias` scales a zero walk. Ablation with one sensor's noise off at a time: accelerometer errors off -> attitude
   0.5-0.7, magnetometer off -> 0.1-0.3, gyro noise off -> unchanged. The alignment reads the tilt from the *biased* mean
   specific force, so the tilt error is the accelerometer bias seen from the rocket (correlation about 1) while the filter
   started with `b_hat = 0` and a diagonal covariance, and the demo lifts off 0.03 s after alignment, leaving no pad time for the
   zero-velocity updates to learn it. `align_on_pad` now builds the attitude block and the attitude-bias cross term from the
   TRIAD response `J_f`, `J_m` (`eq:estimation:pad-covariance`). Test first: the observed cross-covariance over 600 noisy pads
   equals the stated one (`test_tilt_error_and_accelerometer_bias_are_correlated_as_stated`). Attitude NEES burn / coast /
   descent: 1.29 / 1.67 / 1.40 -> 0.95 / 1.04 / 1.00.
5. **Barometer reference error was not modelled** (this round; vertical position 1.2-1.3). The barometer height is measured
   from the pad pressure, the mean of 100 noisy readings: one constant error (0.017 m against a vertical sigma of 0.025 m) that a
   15-state filter cannot carry (vertical position NEES 1.6-2.1 at N = 24-100 on the tuning seeds). `EkfSpec.baro_bias_state` is
   now `None` by default = "on whenever a barometer is fitted" (the alignment already gives its initial sigma); `False`
   keeps 15 states, an explicit `True` without a barometer still raises. Position NEES burn / coast / descent
   0.96 / 1.20 / 1.27 -> 0.85 / 1.05 / 1.08 (the study seeds; 0.92 / 1.23 / 1.28 -> 0.82 / 1.06 / 1.07 on the tuning seeds).
   The architecture note (`architecture-dof-ekf.md`, `baro_bias_state = false`) is now out of date on this default.

Tuned values: none (`q_scale` velocity / angle / accel_bias / gyro_bias all stay 1.0, and the evidence says they would not
help). Old -> new defaults: `baro_bias_state` False -> None (on with a barometer).

## 7. Limits of the study

- N = 100 flights per case (the spec's number). Wall time 22.7 min with 4 workers (15.6 min with 6 on an idle machine).
- Diagonal NEES only; the cross-correlations of the filter are not checked. Item 4 of §6 was a cross-covariance defect that
  the diagonal statistic could not show directly (it was found by ablation); a full-covariance NEES needs the log to store P.
- One deterministic flight: no dispersion of the truth. A study with dispersed rockets and winds (Monte Carlo of the
  flight itself) would test linearisation errors more. The truth starts exactly at the surveyed pad, which is why the burn
  velocity is conservative (§2).
- The filter does not model scale factor and misalignment, and the test IMU has none: `q_scale` is not exercised, and the test
  IMU has no rate random walk, so `q_scale.gyro_bias` / `accel_bias` multiply zero.
- The motor burn is 2 s at 1.85 g; the GPS 4 g loss and a transonic port error need a stronger scenario than the demo rocket.
- Phase means are compared with the single-sample 95 % band; samples within a phase are correlated, so "in band" shares are
  indicative only.
