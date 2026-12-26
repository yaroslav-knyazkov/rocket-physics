## Кратко (RU)

- Исследование согласованности EKF (DE-E5), перезапуск с N = 100 полётов на случай (раньше 6): точка, planar, 6DOF, 6DOF с боковым
  ветром, потеря GPS на участке работы двигателя, ошибка статического порта барометра. NEES/NIS по фазам, сходимость смещений.
- 95 %-границы chi^2 для ANEES на степень свободы при N = 100 (3N = 300 степеней): **0.846 - 1.166** (при N = 6 они были 0.46 - 1.75,
  поэтому старые «в норме» были слабым утверждением).
- NIS всех датчиков 0.94-1.04, в 95 % интервале 0.95; смещения акселерометра и гироскопа сходятся, z rms 1.0-1.2: измерительная
  часть фильтра согласована. Отбраковка: единицы раз на тысячи обновлений.
- **Но по NEES не всё в границах.** Положение: площадка/работа двигателя в норме (0.96), на выбеге 1.20 и на снижении 1.27 выше
  верхней границы. Скорость: у planar/6DOF на снижении 1.79 (у точки 1.23), на выбеге 0.70 ниже нижней. Ориентация: 1.29-1.67 на
  всех фазах после старта, выше границы: фильтр **слегка оптимистичен** по ориентации. Консервативность на работе двигателя (0.2-0.7
  на 6 полётах) для положения исчезла (0.96); для скорости осталась (0.70).
- Потеря GPS: NEES положения 0.39, скорости 0.27 на участке без фиксов (консервативно, фильтр это честно знает), после возвращения
  фиксы принимаются. Ошибка порта барометра по-прежнему не ловится фильтром: NIS барометра 49-117, NEES положения 8.5-12, скорости до 6.6.
- Диагональный NEES (в журнале только sigma); полёт демо-ракеты детерминирован. Время прогона ~15.6 мин (6 процессов).

---

<!-- STATUS: complete -->

# EKF consistency study (DE-E5)

Source: `tests/validation/test_ekf_consistency.py` (marker `validation`), tables in `temporary/ekf_consistency_<case>.md`,
notes in `dev/docs/de-e5-notes.md`. Spec: `architecture-dof-ekf.md` §13.5.

**Run of record: N = 100 flights per case** (`EKF_STUDY_RUNS=100 EKF_STUDY_WORKERS=6`, 7 tests passed in 937 s = 15.6 min on this
machine, seeds 1000-1099). *Previous run:* N = 6; its numbers (planar position 0.73 / 1.23 / 1.38 burn / coast / descent,
velocity 0.73 / 1.00 / 1.35, attitude 0.39 / 0.47 / 0.68; NIS about 1) are superseded: with 6 flights the 95 % band was
0.46-1.75 and nothing above 1.75 could show; the attitude and descent-velocity excesses below were invisible then.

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
  expectation is 3 for uncorrelated, honest errors. Tables give it **per degree of freedom** (1.0 = consistent), averaged over
  the samples of the phase. Attitude error: body-frame rotation vector `log(q_est^-1 q_truth)`.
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

## 2. Results, planar and 6DOF (identical to two digits), point, crosswind

NEES per dof, band [0.846, 1.166]. Marks: ok = inside, HIGH = above (filter optimistic), LOW = below (filter conservative).

| group | phase | planar = 6DOF | in band | point | 6DOF crosswind | verdict (planar) |
|---|---|---|---|---|---|---|
| position | burn | 0.96 | 0.78 | 0.96 | 0.95 | ok |
| position | coast | 1.20 | 0.25 | 1.19 | 1.20 | HIGH (slightly) |
| position | descent | 1.27 | 0.00 | 1.24 | 1.29 | HIGH |
| velocity | burn | 0.70 | 0.23 | 0.70 | 0.79 | LOW |
| velocity | coast | 1.00 | 0.81 | 1.00 | 1.02 | ok |
| velocity | descent | 1.79 | 0.03 | 1.23 | 1.36 | HIGH |
| attitude | burn | 1.29 | 0.19 | 1.29 | 1.29 | HIGH |
| attitude | coast | 1.67 | 0.00 | 1.66 | 1.61 | HIGH |
| attitude | descent | 1.40 | 0.00 | 1.42 | 1.36 | HIGH |

Pad rows (3 samples, not informative): position 0.20, velocity 0.00, attitude 0.93. Worst single flight (phase mean per dof,
planar): position 2.6 / 4.5 / 3.6, velocity 2.0 / 3.1 / 5.7, attitude 5.0 / 8.5 / 8.3 for burn / coast / descent; with
100 flights some tail is expected (the 95 % bound of one flight's NEES per dof is 0.07-3.1 at 3 dof, so about 2.5 % of the sample values
exceed 3.1 per dof by definition), the worst ones are 2-3 times that and none diverged (positions stay at the
metre level; see the NIS below). Crosswind: no worse than the in-plane case.

**Reading.**

- Position is consistent on the burn and slightly optimistic afterwards (1.20 and 1.27 against 1.166): a 3-9 % excess in sigma.
  Not alarming, not zero.
- Velocity on the burn is conservative (0.70; was 0.73 at N = 6 and 0.20-0.27 in the GPS loss case): the burn is the phase of
  largest process noise, and the value is stable across N, so it is real. Harmless to accuracy.
- **Rigid-body velocity on descent is optimistic (1.79 for planar and 6DOF against 1.23 for the point mass; crosswind 6DOF
  1.36).** A point-versus-rigid difference of that size with identical sensors points at the model of the descent, not
  at the sensor noise. At N = 6 this was 1.35 and sat inside that run's wider band.
- **Attitude is optimistic by 1.3-1.7 per dof in every phase after liftoff** (identical for point, planar, 6DOF), where N = 6 gave
  0.4-0.7 (conservative). The pad value (0.93) is fine. The attitude sigma is therefore too small once the rocket moves.
- The measurement side is consistent (below), so the excesses are in the prediction: process noise too small for the
  attitude/gyro model, or the diagonal NEES is inflated by correlations the log cannot show (see §7).

| sensor (planar) | burn NIS/dof | coast | descent |
|---|---|---|---|
| baro (1 dof) | 0.97 | 0.99 | 1.02 |
| GPS position (3) | 0.94 | 1.00 | 0.98 |
| GPS velocity (3) | 0.97 | 0.99 | 0.99 |
| magnetometer (3) | 0.99 | 1.00 | 1.01 |

The share of NIS values inside the 95 % interval is 0.95 for every sensor and phase (pad baro 0.88, 200 updates). Gate
rejections over 100 planar flights (about 50000 baro, 8400 GPS position/velocity each, 16700 magnetometer updates): baro 41,
GPS position 7, GPS velocity 6, magnetometer 21 (about 0.1 % or less).

### Likely causes and tuning options (reported, not changed)

1. *Attitude optimistic (1.3-1.7).* Candidates: (a) gyro white-noise / bias random-walk process noise (`q_gyro` terms) a little
   low for the test IMU, so the attitude covariance shrinks too much between magnetometer updates; (b) magnetometer
   measurement sigma larger than modelled for the truth side (but NIS 1.00 argues against); (c) small-angle error-state
   linearisation or the reset after update; (d) the diagonal NEES mixing in the attitude-gyro-bias correlation the log hides.
   Option: raise attitude process noise by ~1.3-1.7x in sigma^2 and re-run; compare NEES and NIS. The bias z rms (gyro
   1.05-1.12) hints at a gyro-bias sigma about 5-10 % small as well.
2. *Rigid-body descent velocity (1.79 vs 1.23).* Candidates: the filter's strapdown propagation uses a specific-force
   path that does not match the rigid-body truth when the rocket tumbles/falls tail-first (drag-dominated specific force with a
   changing attitude, so attitude error leaks into velocity through `R f`); this is consistent with the attitude excess and
   with velocity descent being the worst phase. Option: tighter attitude (point 1) first; then check the specific-force
   term in the velocity error model.
3. *Burn velocity conservative (0.70).* Candidate: acceleration process noise (thrust/rail) larger than the real
   flight's variability on a deterministic demo. Option: lower the burn-phase acceleration noise, but only after
   a flight with a real motor dispersion exists; leaving it conservative is the safe side.

## 3. Biases (planar, N = 100)

| bias | initial error (rms) | final error | final sigma | final z rms |
|---|---|---|---|---|
| accel x (along the axis) | 1.6e-2 | 4.9e-3 | 4.8e-3 | 1.03 |
| accel y | 1.9e-2 | 5.7e-3 | 5.0e-3 | 1.14 |
| accel z | 1.9e-2 | 7.7e-3 | 6.7e-3 | 1.14 |
| gyro x/y/z | 1.7e-4 / 1.6e-4 / 1.6e-4 | 1.6e-4 / 1.4e-4 / 1.5e-4 | 1.5e-4 / 1.4e-4 / 1.4e-4 | 1.12 / 1.05 / 1.04 |

All three accelerometer biases converge by a factor 2.5-4 (barometer and GPS observe them through the motion) and the filter's
sigma tracks the real error (z rms 1.0-1.14: sigma about 0-14 % small). The gyro bias barely moves in 8 s (the pad alignment
already puts it at its sigma); the filter keeps the sigma honest to within ~10 %.

## 4. GPS loss during the burn (planar)

The receiver loses its fix from t = 0 to burnout + 0.5 s (2100 fixes skipped over 100 flights). NEES per dof, burn / coast /
descent: position 0.39 / 0.96 / 1.18, velocity 0.27 / 0.94 / 1.67, attitude 1.23 / 1.60 / 1.34. In the blind phase the position
and velocity covariance grows and the filter is conservative (0.39 and 0.27 are below the band): it reports honestly that it knows
less. On coast the position is back inside the band and velocity is on 0.94 (just above the lower bound 0.846); the descent excess
of velocity (1.67) and the attitude excess are the same as in the clean planar case. The returning fixes are accepted (gate
rejections: GPS position 5, GPS velocity 5, over 100 flights). The loss costs accuracy only in the covariance: the lateral state
barely moves on a vertical rail. A harder test (a stronger motor on a tilted rail with a crosswind: real horizontal drift during
the blind phase) is left to a scenario with more thrust.

## 5. Barometer port error (planar)

An unmodelled static-port error `c_p q` with `c_p = 0.1` from Mach 0.06 (about 30 m/s on this rocket; 55 Pa, 4.6 m):

| quantity | clean | port error |
|---|---|---|
| baro NIS/dof, burn / coast / descent | 0.97 / 0.99 / 1.02 | 117 / 49 / 98 |
| baro NIS in the 95 % interval | 0.95 | 0.43 / 0.55 / 0.42 |
| baro updates rejected by the gate (of ~50000) | 41 | 19361 |
| position NEES/dof, burn / coast / descent | 0.96 / 1.20 / 1.27 | 2.1 / 8.5 / 12.0 |
| velocity NEES/dof, burn / coast / descent | 0.70 / 1.00 / 1.79 | 0.85 / 1.8 / 6.6 |
| accel z bias z rms | 1.14 | 2.4 |

The innovations show the error at once (NIS two orders over expectation), the gate throws away 39 % of the readings that cannot
be explained and GPS carries the height, but the position is no longer consistent (NEES 8-12): the filter trusts the readings that
pass the gate and absorbs the port error into the accelerometer-z bias (z rms 2.4). An estimated barometer bias
(`baro_bias_state = true`) would absorb a slowly varying part; a transonic error that depends on Mach needs a model (the
`port_error` table is the truth side only; there is no filter-side correction). That is the user's decision to make; the option
is reported, not changed.

## 6. Findings fixed during the study

1. **Liftoff threshold** (DE-E4 risk). A fixed 2 g did not fire for T/W 1.85: zero-velocity updates kept pulling the velocity
   to zero for ~0.5 s after ignition. The threshold now follows the specific force measured on the pad
   (`f_pad + max(0.1 f_pad, 6 s_f)`, `[avionics.ekf] liftoff_fraction, liftoff_sigmas`), samples past half way are not used for
   zero-velocity updates, and two baro/GPS rejections on the pad end the pad phase. Liftoff is detected at t = 0.03 s; velocity
   NEES in the first 0.5 s: 18 -> 2.3 (per 3 dof, one seed).
2. **Point-mass velocity NEES after apogee** (27 in the DE-E4 note; 70-140, sum over three components, on a re-run with seed
   42 and the new liftoff rule; 0.85 per dof after the fix at N = 6, 1.23 at N = 100). The cause was the sensors' truth, not the
   filter: the point mass turns its axis with the air-relative velocity, at 2.3 rad/s near apogee, and the model reports no
   angular acceleration. The IMU truth used `alpha = 0` while the velocity of the IMU point (`v + omega x r`) changed by
   `Delta omega x r`, so the specific force omitted an impulse of 0.2 m/s (IMU 0.5 m from the CG) and the filter's velocity was
   biased by that, with a spread that did not know it. `Sensing` now differences the rate when a model gives a rate and no
   `alpha`. A rigid body is unchanged (its own `alpha`).

## 7. Limits of the study

- N = 100 flights per case (the spec's number). Done; wall time 15.6 min with 6 workers (the 1 h estimate in the earlier draft
  was pessimistic).
- Diagonal NEES only; the cross-correlations of the filter are not checked. The attitude and descent-velocity excesses may
  partly be correlation the diagonal statistic cannot separate; a full-covariance NEES needs the log to store P.
- One deterministic flight: no dispersion of the truth. A study with dispersed rockets and winds (Monte Carlo of the
  flight itself) would test linearisation errors more.
- The filter does not model scale factor and misalignment, and the test IMU has none: `q_scale` is not exercised.
- The motor burn is 2 s at 1.85 g; the GPS 4 g loss and a transonic port error need a stronger scenario than the demo rocket.
- Phase means are compared with the single-sample 95 % band; samples within a phase are correlated, so "in band" shares are
  indicative only.
