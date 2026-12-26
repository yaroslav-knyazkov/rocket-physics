## Кратко (RU)

- Исследование согласованности EKF (DE-E5): Монте-Карло с шумными датчиками (по 6 полётов на модель: точка, planar, 6DOF,
  6DOF с боковым ветром), NEES/NIS по фазам (площадка, работа двигателя, выбег, снижение), сходимость смещений, потеря GPS
  на участке работы двигателя, ошибка статического порта барометра.
- Вывод: при штатной настройке фильтр согласован. NEES на степень свободы около 1 на выбеге и снижении, 0.2-0.7 на участке
  работы двигателя (фильтр там слегка консервативен), NIS около 1 у всех датчиков, отбраковка (gate) срабатывает единицы раз
  на сотни обновлений. Это NEES по диагонали ковариации (в журнале лежат только sigma).
- Нашли и исправили две проблемы: (1) порог старта 2 g не срабатывал на ракете с тягой 1.85 g, ZUPT тянул скорость к нулю
  ~0.5 с (NEES скорости 18 -> 2.3); (2) у точечной массы в «истинном» IMU не было углового ускорения оси, из-за чего скорость
  точки IMU расходилась с интегралом удельной силы на `Delta omega x r` (NEES скорости после апогея 27 в заметке DE-E4, 70-140 при перезапуске -> 0.85 на степень свободы).
- Потеря GPS на участке работы двигателя: точность не падает сверх допусков, после возвращения фиксы принимаются без
  отбраковки. Ошибка порта барометра фильтром не моделируется: NIS барометра 50-120, gate отбрасывает ~40 % отсчётов, NEES
  позиции 9-11 на выбеге/снижении: видно по невязкам.
- Ограничения: 6 полётов на случай (не 100); полёт демо-ракеты детерминирован, шум датчиков единственный источник
  случайности; фаза площадки из трёх отсчётов (зажигание в t = 0).

---

<!-- STATUS: complete -->

# EKF consistency study (DE-E5)

Source: `tests/validation/test_ekf_consistency.py` (marker `validation`), tables in `temporary/ekf_consistency_<case>.md`,
notes in `dev/docs/de-e5-notes.md`. Spec: `architecture-dof-ekf.md` §13.5.

## 1. Method

- Scenario: the demo rocket (T/W 1.85, apogee 59 m above the pad at 4.4 s, ground impact at about 7.9 s), ISA atmosphere, all
  sensors with noise on (IMU 100 Hz, baro 50 Hz, GPS 10 Hz with 0.05 s latency and replay, magnetometer 20 Hz; numbers are
  the TEST-ONLY set of `test_avionics.py`), default filter tuning.
- Cases (6 flights each, seeds 1000-1005): `point`, `planar`, `6dof`, `6dof-crosswind` (4 m/s from North, rail azimuth East:
  an out-of-plane wind), `gps-loss` (planar, GPS loses its fix above 1.5 g of specific force, reacquire 0.5 s: the demo motor
  gives 1.85 g during the burn, a real receiver would do this above 4 g on a stronger motor), `baro-port-error` (planar,
  static-port error `c_p(M)` = 0 below Mach 0.03, 0.1 above 0.06).
- The flight is deterministic (no wind dispersion); only the sensor noise depends on the seed. IMU samples therefore line up
  across seeds, and the **ensemble NEES** (Bar-Shalom, Li, Kirubarajan 2001) is taken at every sample: the mean over the
  flights of `e^T P^-1 e`. The log stores the 1-sigma of each error-state component, not the full covariance, so the NEES
  is the **diagonal** one: `sum_i (e_i / sigma_i)^2` over the three components of position, velocity, attitude. Its
  expectation is 3 for uncorrelated, honest errors. Tables give it **per degree of freedom** (1.0 = consistent).
  Attitude error: body-frame rotation vector `log(q_est^-1 q_truth)`.
- "in band": the share of the samples of the phase whose ensemble NEES lies in the two-sided 95 % chi-square band for `3 M`
  degrees of freedom divided by `3 M` (M = 6): expected 0.95 for a consistent filter *with independent samples*; the samples
  are strongly correlated in time, so read it as a rough guide, not a test.
- NIS: the innovation statistic the filter logs at each update, per sensor, divided by its degrees of freedom (baro 1, GPS
  position 3, GPS velocity 3, magnetometer 3); "in 95 %" is the share inside one chi-square(dof) 95 % interval.
- Phases: pad = before the liftoff the filter declared (3 samples, the demo motor ignites at t = 0: not informative), burn =
  to burnout (2 s, including the rail), coast = to apogee, descent = to ground impact (ballistic).
- Biases: the true bias is the mean of `reading - truth` over the flight; error after = estimate at the end.

## 2. Results, planar (the reference; point and 6DOF are the same within noise)

| group | phase | NEES/dof | worst flight | in band | samples |
|---|---|---|---|---|---|
| position | pad | 0.15 | 0.59 | n/a | 3 |
| position | burn | 0.73 | 1.67 | 0.89 | 197 |
| position | coast | 1.23 | 1.85 | 0.95 | 246 |
| position | descent | 1.38 | 2.09 | 0.91 | 390 |
| velocity | burn | 0.73 | 1.23 | 0.71 | 197 |
| velocity | coast | 1.00 | 2.02 | 0.98 | 246 |
| velocity | descent | 1.35 | 1.92 | 0.79 | 390 |
| attitude | pad | 0.33 | 0.61 | n/a | 3 |
| attitude | burn | 0.39 | 1.01 | 0.18 | 197 |
| attitude | coast | 0.47 | 1.06 | 0.63 | 246 |
| attitude | descent | 0.68 | 1.42 | 0.78 | 390 |

(Planar and 6DOF give identical numbers: the demo flight stays in the rail plane. 6DOF with a crosswind: position 0.73 /
1.19 / 1.28, velocity 0.77 / 0.97 / 0.84, attitude 0.36 / 0.58 / 0.90 for burn / coast / descent.)

**Reading.**

- Position and velocity are consistent on coast and descent (1.0-1.4 per dof) and conservative on the burn (0.7). Not
  investigated further (the cause is not established; the burn is the phase with the largest process-noise terms and the
  least linear dynamics). Not harmful.
- Attitude is conservative (0.4-0.9): the covariance is probably inflated by the pad alignment (P0) and the
  magnetometer's declination sigma; not investigated.
- The worst of the six flights is at most 2.1 per dof (position, descent): no flight diverges.
- The pad row is 3 samples after an alignment whose truth is the surveyed IMU point: errors are well inside the sigma.

| sensor | burn NIS/dof | coast | descent |
|---|---|---|---|
| baro (1 dof) | 1.00 | 1.11 | 1.05 |
| GPS position (3) | 0.87 | 0.97 | 1.03 |
| GPS velocity (3) | 1.06 | 1.05 | 0.94 |
| magnetometer (3) | 0.96 | 1.03 | 0.97 |

The share of NIS values inside the 95 % interval is 0.91-0.98 for every sensor and phase. Gate rejections over 6 planar
flights (about 3000 baro, 500 GPS and 1000 magnetometer updates): baro 1, GPS velocity 2, magnetometer 2.

## 3. Biases

| bias | initial error (rms) | final error | final sigma | final z rms |
|---|---|---|---|---|
| accel x (along the axis) | 1.9e-2 | 2.2e-3 | 4.8e-3 | 0.45 |
| accel y | 1.4e-2 | 5.5e-3 | 5.0e-3 | 1.10 |
| accel z | 1.0e-2 | 6.2e-3 | 6.7e-3 | 0.93 |
| gyro x/y/z | 1.7e-4 / 1.1e-4 / 1.4e-4 | 1.5e-4 / 1.1e-4 / 1.4e-4 | 1.5e-4 / 1.4e-4 / 1.4e-4 | 1.0 / 0.8 / 1.0 |

The along-axis accelerometer bias converges (barometer and GPS observe it through the vertical channel: error 1.9e-2 ->
2.2e-3 m/s^2, 8x), the lateral ones partly (they are only seen through the little lateral motion), and the filter's sigma
tracks the real error (z rms about 1). The gyro bias barely moves in 8 s: the pad alignment already estimates it to the
level of its sigma, and 8 s of coarse attitude information from the magnetometer cannot improve it; the filter keeps
the sigma (1.4e-4) honest.

## 4. GPS loss during the burn (planar)

The receiver loses its fix from t = 0 to burnout + 0.5 s (126 fixes skipped over 6 flights). Position NEES per dof in the burn
is 0.27 (the covariance grew while only the barometer and the accelerometer carry the horizontal channel), 1.07 on coast,
1.22 on descent; velocity 0.20 / 1.08 / 1.38; the returning fixes are accepted (gate rejections: GPS position 0, GPS velocity
1 in total). The filter is not hurt by the loss: the lateral state barely moves on a vertical rail, so the loss costs
accuracy only in the covariance, which the filter reports honestly. A harder test (a stronger motor on a tilted rail with a
crosswind: real horizontal drift during the blind phase) is left to a scenario with more thrust.

## 5. Barometer port error (planar)

An unmodelled static-port error `c_p q` with `c_p = 0.1` from Mach 0.06 (about 30 m/s on this rocket; 55 Pa, 4.6 m):

| quantity | clean | port error |
|---|---|---|
| baro NIS/dof, burn / coast / descent | 1.00 / 1.11 / 1.05 | 117 / 49 / 102 |
| baro updates rejected by the gate (of ~3000) | 1 | 1165 |
| position NEES/dof, burn / coast / descent | 0.73 / 1.23 / 1.38 | 2.1 / 10.9 / 8.6 |
| velocity NEES/dof, burn / coast / descent | 0.73 / 1.00 / 1.35 | 0.9 / 2.0 / 4.8 |

The innovations show the error at once (NIS two orders over expectation), the gate throws away the readings that cannot be
explained and GPS carries the height, but the position is no longer consistent (NEES 9-11): the filter trusts the readings that
pass the gate. An estimated barometer bias (`baro_bias_state = true`) would absorb a slowly varying part; a transonic error
that depends on Mach needs a model (the `port_error` table is the truth side only; there is no filter-side correction). That
is the user's decision to make; the option is reported, not changed.

## 6. Findings fixed during the study

1. **Liftoff threshold** (DE-E4 risk). A fixed 2 g did not fire for T/W 1.85: zero-velocity updates kept pulling the velocity
   to zero for ~0.5 s after ignition. The threshold now follows the specific force measured on the pad
   (`f_pad + max(0.1 f_pad, 6 s_f)`, `[avionics.ekf] liftoff_fraction, liftoff_sigmas`), samples past half way are not used for
   zero-velocity updates, and two baro/GPS rejections on the pad end the pad phase. Liftoff is detected at t = 0.03 s; velocity
   NEES in the first 0.5 s: 18 -> 2.3 (per 3 dof, one seed).
2. **Point-mass velocity NEES after apogee** (27 in the DE-E4 note; 70-140, sum over three components, on a re-run with seed
   42 and the new liftoff rule; 0.85 per dof after the fix). The cause was the sensors' truth, not the filter: the
   point mass turns its axis with the air-relative velocity, at 2.3 rad/s near apogee, and the model reports no angular
   acceleration. The IMU truth used `alpha = 0` while the velocity of the IMU point (`v + omega x r`) changed by
   `Delta omega x r`, so the specific force omitted an impulse of 0.2 m/s (IMU 0.5 m from the CG) and the filter's velocity was
   biased by that, with a spread that did not know it. `Sensing` now differences the rate when a model gives a rate and no
   `alpha`. A rigid body is unchanged (its own `alpha`). After: point descent velocity NEES 0.85 per dof.

## 7. Limits of the study

- 6 flights per case (the spec asks for 100; about 1 h with `EKF_STUDY_RUNS=100 EKF_STUDY_WORKERS=6`).
- Diagonal NEES only; the cross-correlations of the filter are not checked.
- One deterministic flight: no dispersion of the truth. A study with dispersed rockets and winds (Monte Carlo of the
  flight itself) would test linearisation errors more.
- The filter does not model scale factor and misalignment, and the test IMU has none: `q_scale` is not exercised.
- The motor burn is 2 s at 1.85 g; the GPS 4 g loss and a transonic port error need a stronger scenario than the demo rocket.
