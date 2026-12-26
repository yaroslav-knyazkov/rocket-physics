# Reduction error study: 6DOF to a vertical plane

## Кратко (RU)

- Что сделано: 6DOF-полёт тестового ракеты принят за истину; в моменты (выход с рейки, burnout, середина выбега, apogee-3 с) состояние сведено к плоскости тремя способами (air-relative, ground-velocity, launch-plane) и долетело до апогея планарной 3DOF и планарной материальной точкой. Сравнение — по высоте апогея `e_h`, времени `e_t` и горизонтальному положению `e_xy`.
- Без ветра планарная 3DOF воспроизводит 6DOF до 1e-6 отн. при любом способе (тождество, проверяется тестом). Разница материальной точки (1-3 м) — ошибка модели, не редукции.
- Боковой ветер 5 м/с: air-relative даёт ошибку апогея 0,4 м у схода с рейки и 0,02 м после burnout; ground-velocity — 9,7 м у схода и 0,16 м после burnout; launch-plane — 10 и 3 м. Ошибка растёт как квадрат бокового ветра (10 м/с: 39 м / 0,4 м).
- Для отчёта по аэротормозам (плоскость по скорости относительно земли, боковой ветер отброшен): после burnout этот выбор стоит < 0,4 м по апогею (< 2e-4 отн.) при ветре до 10 м/с; значимо только в первые секунды после рейки. Положение апогея по земле (`e_xy`) планарная модель вообще не воспроизводит (дрейф 10-100 м) — это не её задача.
- Реалистичный профиль ветра (3-16 м/с, поворот 70 градусов): все способы < 0,9 м по апогею (после burnout < 0,45 м); граница eps_D выполняется с запасом ~100x.
- Вывод: использовать air-relative; ground-velocity допустим после burnout. Числа — для тестовой ракеты (ниже), не для реальной.

## 1. What was studied

`dev/docs/architecture-dof-ekf.md` §6.5 asks how much apogee prediction is lost when a 3D flight is reduced to a vertical plane (`simulations/reduction.py::reduce`). This study answers it with the validation suite `tests/validation/test_reduction.py` (marker `validation`, excluded from the default run; about 33 min for the full table; CSV and markdown go to `temporary/reduction_study.{csv,md}`).

**Truth** is a 6DOF flight of a test-only rocket. **Predictions** start from the 6DOF state at four reduction times `t_r`, reduce it with each method, and fly to the apogee with (a) the planar 3DOF, (b) the planar point mass, and (c) the 3D point mass from the unreduced state (R5, the "no reduction" point-mass reference). The 6DOF restarted from the unreduced state reproduces the truth to 1e-9 (a test), so `e_reduction = (a) - (d)` of §6.5 is simply `e_h` of the planar 3DOF.

### 1.1 Test-only rocket (invented numbers, NOT a real vehicle)

18 kg at lift-off (15 kg dry + 3 kg propellant), 3.0 m long, 0.16 m diameter, `c_x0 = 0.3` (linearized aero), normal-force slope 5 /rad with CP at 2.0 m, CG about 1.7 m, pitch inertia 10 kg m^2, thrust 1800-2000 N for 3 s, rail 5 m, constant air density 1.225 kg/m^3, flat earth, site elevation 100 m. Apogee about 2.3-2.4 km, burnout speed about 250 m/s, apogee at about 21 s. Integration: RK4, `max_step = 0.02 s` for truth and predictors alike (the planar 3DOF is slow; the grid is the same on both sides, so the comparison is consistent; apogee times are resolved to 0.02 s only).

Rocket stiffness is deliberately low: the solver refuses a step with `omega_n dt > 0.3` and the 2 ms grid of a realistic stiff rocket would be too slow to study. Absolute errors of a real rocket will differ; the **ordering** of methods and the scaling with wind and time are what carries over.

### 1.2 Methods and predictors

| Method | Plane (vertical, horizontal axis `e_p`) | Wind inside the plane |
|---|---|---|
| `air-relative` (R3) | direction of the horizontal air-relative velocity `v - w` | `w` in-plane plus vertical; `(v-w)` is kept exactly |
| `ground-velocity` | direction of the horizontal ground velocity (the plane of the user's report) | crosswind dropped; air-relative speed in the plane is too small by the crosswind part |
| `launch-plane` | azimuth of the rail | in-plane part |

Metrics: `e_h = h_apogee,pred - h_apogee,6DOF` (m, positive: the prediction is too high); `e_xy`: horizontal distance (m) between the predicted and the 6DOF position at apogee.

### 1.3 Cases

Rail points East (azimuth 90). Tilt = 90 - rail elevation. Wind "from 90" is a headwind; "from 270" a tailwind; "from 0" (North) a crosswind. Reduction times: `rail+0.5s` (0.5 s after leaving the 5 m rail, still burning), `burnout` (3.0 s), `mid-coast` (half-way burnout to apogee, about 12 s), `apogee-3s`.

## 2. Results

All values are in metres, `e_h` for the planar 3DOF unless stated. A "0" is below 5e-4 m (no-wind and in-plane wind rows are zero to the 1e-6 relative level tested).

### 2.1 Apogee error of the planar 3DOF, `e_h` (m)

| Case (tilt) | Start | air-relative | ground-velocity | launch-plane |
|---|---|---|---|---|
| no wind (0, 5, 10 deg) | all four | 0 | 0 | 0 |
| head 5 m/s, tail 5 m/s (5 deg) | all four | 0 | 0 | 0 |
| shear along the flight (head, 1 to 11 m/s over 4 km) | all four | 0 | 0 | 0 |
| cross 5 m/s (5 deg) | rail+0.5s | +0.43 | +9.69 | +10.24 |
| | burnout | +0.02 | +0.16 | +3.18 |
| | mid-coast | 0.00 | +0.06 | +0.50 |
| | apogee-3s | 0.00 | +0.004 | -0.02 |
| cross 10 m/s (5 deg) | rail+0.5s | +0.89 | +38.8 | +41.2 |
| | burnout | +0.04 | +0.37 | +12.8 |
| | mid-coast | 0.00 | +0.18 | +2.30 |
| | apogee-3s | 0.00 | +0.05 | +0.17 |
| cross 5 m/s (0 deg, vertical rail) | rail+0.5s | 0 | 0 | +10.1 |
| | burnout | 0 | 0 | +2.99 |
| cross 5 m/s (10 deg) | rail+0.5s | +0.55 | +9.49 | +10.04 |
| | burnout | +0.03 | +0.19 | +3.15 |
| | mid-coast | 0.00 | +0.08 | +0.62 |
| cross shear (1 to 11 m/s over 4 km, 5 deg) | rail+0.5s | +0.21 | +0.93 | +0.96 |
| | burnout | +0.07 | +0.19 | +0.56 |
| | mid-coast | 0.00 | +0.10 | +0.14 |
| realistic profile (3-16 m/s, 60 to 130 deg veer), 0 deg | rail+0.5s | +0.73 | +0.89 | +0.67 |
| | burnout | +0.19 | +0.44 | +0.05 |
| | mid-coast | 0.00 | +0.27 | +0.01 |
| | apogee-3s | 0.00 | -0.22 | 0.00 |
| realistic profile, 5 deg | rail+0.5s | +0.43 | +0.61 | +0.67 |
| | burnout | +0.20 | +0.26 | +0.05 |
| | mid-coast | +0.00 | +0.21 | +0.01 |
| | apogee-3s | 0.00 | +0.07 | 0.00 |
| realistic profile, 10 deg | rail+0.5s | +0.31 | +0.60 | +0.64 |
| | burnout | +0.16 | +0.18 | +0.05 |
| | mid-coast | 0.00 | +0.13 | +0.01 |

Apogees are 2.25-2.39 km, so 1 m is about 4e-4 relative. In the vertical-rail crosswind case (0 deg) the rocket weathercocks and drifts down-wind, so the ground-velocity plane lines up with the air-relative one and both are exact; only `launch-plane` (fixed East plane) misses.

Apogee-time errors `e_t` are within the 0.02 s grid for the 3DOF predictor in every case (largest 0.2 s: launch/ground plane, 10 m/s crosswind, at rail exit).

### 2.2 Position at apogee, `e_xy` (m), planar 3DOF

A planar model has no sideways motion after the start, so the crosswind drift of the remaining flight is not reproduced; this is outside what the reduction is meant to give, and is shown to avoid a misreading.

| Case | Start | air-relative | ground-velocity | launch-plane |
|---|---|---|---|---|
| cross 5 m/s (5 deg) | rail+0.5s | 60 | 179 | 188 |
| | burnout | 74 | 23 | 168 |
| | mid-coast | 37 | 3 | 68 |
| | apogee-3s | 12 | 0.3 | 21 |
| cross 10 m/s (5 deg) | burnout | 101 | 35 | 334 |
| | mid-coast | 50 | 5 | 135 |
| realistic profile (5 deg) | burnout | 27 | 20 | 71 |
| | mid-coast | 43 | 5.5 | 36 |

Note the trade: **air-relative is the best predictor of apogee height; ground-velocity is the better predictor of where the apogee is over the ground** (its plane follows the ground track, so the dropped drift matters less). In the no-wind and in-plane-wind cases the planar 3DOF position error is below 1e-11 m (exact), while the point mass is 0.5-31 m off (no weathercocking).

### 2.3 What is model error and what is reduction error

The planar point mass and the R5 (3D point mass) differ from the 6DOF truth even **without wind** (not a reduction error: the point mass has no weathercocking, no angle-of-attack drag): `e_h` at tilt 5 deg is -1.26 / -0.84 / -0.77 / -0.45 m at the four starts (-3.05 / -1.42 / -1.20 / -0.48 m at 10 deg; zero for a vertical rail). This is the floor for any point-mass predictor. With a crosswind the point mass differs further (cross 10 m/s, rail exit: +8.7 m) but the reduction method's share is then small after burnout.

Point-mass check of the reduction itself (planar point mass minus R5, uniform wind, after burnout): `air-relative` reproduces the 3D point mass apogee to < 1e-6 relative in every uniform-wind case (asserted). `ground-velocity` is off by up to 0.17 m (cross 5 m/s, burnout) and 0.37 m (10 m/s).

### 2.4 The `eps_D` bound under shear (point mass, after burnout)

`eps_D = (max |w_perp(h) - w_perp(h_r)| / V)^2`, the air-relative error must stay below `eps_D x (vacuum apogee - R5 apogee)` (§6.5, asserted for every shear case and start after burnout).

| Case | Start | eps_D | drag loss (m) | measured abs(R3 - R5) (m) | bound (m) |
|---|---|---|---|---|---|
| cross shear (5 deg) | burnout | 0.087 | 1294 | 0.094 | 112 |
| | mid-coast | 0.0032 | 48.7 | 0.0013 | 0.158 |
| | apogee-3s | 3.2e-5 | 0.59 | 1e-6 | 1.9e-5 |
| realistic profile (0 deg) | burnout | 0.285 | 1304 | 0.263 | 371 |
| | mid-coast | 0.0051 | 48.8 | 0.0016 | 0.25 |
| realistic profile (5 deg) | burnout | 0.048 | 1281 | 0.198 | 62 |
| | mid-coast | 0.0013 | 51.0 | 0.0015 | 0.065 |
| | apogee-3s | 1.2e-5 | 0.82 | 7e-7 | 9.5e-6 |
| realistic profile (10 deg) | burnout | 0.018 | 1232 | 0.151 | 22 |
| | mid-coast | 0.0006 | 53.0 | 0.0013 | 0.032 |
| head shear | any | about 0 | | 0 (to 1e-12) | 0 |

The bound holds in every case and start after burnout. It is conservative by a factor 150-500 at burnout, 25-100 at mid-coast and 10-20 near the apogee (the bound takes the worst crosswind change over the climb; the error is of second order). The test adds 1e-6 m to the bound for integration noise; the apogee-3s margins are above it.

## 3. Conclusions

1. **Which method:** `air-relative`. It is exact for any wind in the plane of the flight (head, tail, in-plane shear), exact in a uniform wind for the point mass, and has the smallest apogee error in every crosswind and shear case: 0.4 m (5 m/s) / 0.9 m (10 m/s) at rail exit, 0.02-0.04 m at burnout, 0 afterwards, and under a realistic profile at most 0.2 m after burnout. It is also the only one whose error has a bound (`eps_D`).
2. **How big is the error:** the apogee error from the reduction is proportional to the square of the crosswind that was dropped, and falls with the speed (it is large only on the rail and in the first second of flight, when the speed is 30-100 m/s). For the user's choice (ground-velocity plane, crosswind dropped), at 5 m/s crosswind: 9.7 m if the reduction is done at rail exit, 0.16 m at burnout, 0.06 m at mid-coast, 0.004 m 3 s before apogee; at 10 m/s: 39 / 0.37 / 0.18 / 0.05 m. Under a realistic profile (veer, 3-16 m/s) it is 0.6-0.9 m at rail exit and 0.2-0.4 m at burnout.
3. **When it matters:** only if the planar predictor is started on or just after the rail. An air-brake predictor that starts at burnout (the usual place) pays under 0.4 m (< 2e-4 relative) for dropping the crosswind in the ground-velocity plane, for winds up to 10 m/s; that is far below the in-plane wind knowledge, the drag model and the point-mass model error (0.4-3 m even without wind, section 2.3). `launch-plane` is the worst: 3 m (5 m/s) and 13 m (10 m/s) at burnout; do not use it with wind unless the flight stays in the launch plane.
4. **Ground position:** the planar model does not give the apogee position over the ground in a crosswind (10-100 m error). Use the 3D point-mass or 6DOF run for that; among the planes, ground-velocity is closest.
5. **Interface note, found by this study:** `reduce()` reads a wind **profile** at `frame.altitude` (above sea level: `site.elevation` plus height above the pad), whereas wind models and the flight evaluate at the height above the pad. A caller with a site elevation must shift the profile argument; the study does (`_hint`). Before the fix the test showed a spurious 0.15 m error at burnout in an in-plane shear case. This is a convention to document, or to align, in `reduce`/DE-R1 (reported to the orchestrator; not changed here).

## 4. Reproduce

`PYTHONPATH=src;tests pytest -m validation tests/validation/test_reduction.py` (opt-in; about 33 minutes for the table, 1 test per case group). The full row-level table (every case, start, method, predictor; `e_h`, `e_t`, `e_xy`, dropped crosswind, airspeed, `eps_D`) is `temporary/reduction_study.csv`.
