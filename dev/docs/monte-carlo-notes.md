## Кратко (RU)

- Заметки: Монте-Карло, консольный вывод, демо (ветка monte-carlo). Всё сделано, ворота зелёные.
- Монте-Карло: выборка -> один конкретный сценарий -> обычный полёт, опционально пул процессов; у каждой выборки свой поток случайных чисел и свой `scenario.seed`.
- Вывод: один файл `presentation/layout.py` задаёт все секции; `FlightInfo(result)` / `MonteCarloInfo(study)` дают `info_*` (печать) и `data_*` (словарь).
- Демо: `examples/demo_flight.py` + `demo_rocket.toml` (выдуманная ракета, числа-заглушки).
- Открытые вопросы внизу (аддитивный разброс для списков, коррелированные выборки, ограничение 120 с).

# Monte Carlo, console output, demo: notes

## What was built
- `config/dispersion.py`: `normal [mean, sigma]`, `uniform [low, high]`, `scale_normal [sigma]` (factor `1 + sigma N(0,1)` on the nominal value, the only form for a list). Dotted paths with list indices. Unknown path, non-number target, list with an absolute distribution, bad parameters: `ConfigError` before any flight. `Scenario.dispersion` holds it.
- `metrics/dispersion.py`: statistics (mean, std, standard error of the mean, 5/50/95 %), landing ellipse, `fraction_below` with its standard error.
- `simulations/monte_carlo.py`: sample k stream = `SeedSequence(seed, spawn_key=(k,))`; the sample's own `scenario.seed` comes from a child of that stream (draws unchanged); `api.monte_carlo_sample(config, k)` rebuilds the scenario of any sample. A failing sample is listed with its reason and counted. Only metrics are kept.
- `simulations/flight_history.py` + `BodyAero` in `scenario_models.py`: Mach, q, Cd, drag, canopy drag, thrust, mass, acceleration, from the same models (one drag formula). March logs `chute_cd_area` in `trajectory.aux`; column 0 is zero for every start state (a canopy opens at apogee or on the way down, never before the first step).
- `config_echo` of a scenario flight now holds the scenario (so `FlightInfo(result)` needs nothing else).
- `presentation/`: `layout.py` (all sections), `render.py`, `flight_info.py`, `monte_carlo_info.py`. ASCII only; prints on cp1252.
- `examples/demo_flight.py`, `examples/demo_rocket.toml`.

## Conventions
- Landing ellipse: 1-sigma semi-axes of the sample covariance of (North, East); bearing of the major axis clockwise from North, in [0, 180). 1-sigma holds 39 % in 2D, 2.4477 sigma holds 95 % (Gaussian).
- `inputs[path]` holds the drawn value, or the factor for `scale_normal`; the console labels each as `(value)` or `(factor)`.
- Mass: `dry_mass` shifts the initial mass; `propellant_mass` sets initial mass and flow rate together (consistent); `thrust_curve.F` changes impulse, not propellant mass. Refused: `motor.burn_time`, `motor.thrust_curve.t`, rocket reference area / diameter / length / geometry, `seed`.
- Acceleration in the history is kinematic (includes gravity), by central differences, zero after touch-down. It includes the instant canopy opening (no inflation in the model): the demo shows about 18 g at main deployment.
- Workers: models added with `register_model` need `workers=1` (clear error). Many workers may run out of memory through BLAS thread pools: set `OPENBLAS_NUM_THREADS=1` before numpy is imported (the demo does); a dead worker gives a clear error. The child processes import the same tree through `PYTHONPATH`.

## Demo numbers (150 samples, 8 processes, step 0.05 s, about 4 min)
Single flight: apogee 1968 m above the pad at 19.3 s, max Mach 0.71, rail exit 26.6 m/s (3 m rail), landing speed 6.9 m/s under the main, flight time 98 s, landing 489 m from the pad. Study: apogee 1971 +- 116 m (std err 9.5 m), landing distance 488 +- 85 m, landing speed 6.9 +- 0.4 m/s, 0 failures, ellipse 89 x 28 m (1 sigma), major axis bearing 94 deg.
Plausible: 2.6 kN s into 9.3 kg gives roughly 2 km with Cd 0.6-0.7; rail exit above the usual 15-20 m/s; main-chute descent about 6 m/s. Landing is West of the pad: the point mass flies into the relative wind, so the climb arcs towards the rail's direction (gravity turn, 740 m West at apogee); a stable real rocket would stay nearer the rail line. The wind then carries it East on the way down.

## LaTeX concerns (notes only; no LaTeX edited; `test_model_docs.py` passes)
- Monte Carlo: per-field sampling, per-sample streams, ellipse convention, standard error of a mean and of a fraction.
- Aero history: q = rho V^2 / 2, drag = q S Cd from the one drag formula, canopy drag on top; Mach NaN without a speed of sound.
- Kinematic acceleration versus accelerometer reading.

## Open questions
1. Additive spread for a list (wind directions, a thrust curve offset): only a factor exists now; the demo scales directions by 1 +- 3 % (about +-8 deg).
2. Correlated draws (wind speed with direction, thrust with burn time): none yet.
3. `run_flight_from_scenario` stops at 120 s; a high apogee with a slow drogue does not land (the demo is sized to land at about 98 s). Should the duration be a scenario field?
4. The demo coarse step (0.05 s) is for speed; accuracy against 0.01 s was not measured here.
5. Thrust phase drag uses the coasting table (lower base drag while burning is missing).
