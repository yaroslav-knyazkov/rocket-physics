## Кратко (RU)

- Член ансамбля теперь останавливается на земле: время касания находится бисекцией (как сход с рельса), после этого член лежит в точке посадки (Down = 0, скорость 0), прогон заканчивается, когда сели все. `landings` даёт настоящую скорость удара. События: `rail_exit`, `burnout`, `apogee`, `parachute_open`, `ground_impact`.
- Упрощённый парашют по `parachute.tex`: сопротивление `-1/2 rho CdA |v_rel| v_rel` относительно движущегося воздуха; открытие в апогее (+ задержка) или на заданной высоте над стартом на спуске; список парашютов (тормозной + основной, сопротивления складываются). Блок `recovery` необязателен, схема остаётся v2.
- Жёсткость: шаг с открытым куполом дробится, пока `rho CdA V / m * dt <= 0.25`; если нужно больше 10 000 частей, бросается `ModelError`.
- Без парашюта посадки отличаются от прежних на старую ошибку линейной интерполяции (шаг 0.01 с: 3e-6 с, 1.5e-5 м, 3.5e-5 м/с).

# Descent notes: ground stop and simplified parachute

Files: `simulations/march.py` (step loop, events), `simulations/deployment.py` (which canopy is
open for which member), `simulations/flight.py` (`run_flight`, landings, event log),
`dynamics/parachute.py` (drag, descent speed, stiffness rate), `config/recovery.py` (scenario
block), `dynamics/translational.py` (`chute_cd_area`, `ForceSources.air_density`).

## Ground stop

- Ground is flat at the pad altitude (`frame.altitude(0)`). A flying member lands when its height
  goes from above zero to zero or below in a step. The step is cut at the touch-down time found
  by bisection (tolerance 1e-12 s), exactly like the rail release.
- After that the member is held at `(x, y, 0, 0, 0, 0, m)` at every later sample, and the full
  ensemble step is overwritten for it, so other members are untouched (rows are independent).
- The run ends at the first sample at which every member has landed, so
  `trajectory.t` can be shorter than `t_grid`. Members that never land run to the end.
- `Landing.speed` is the ground speed at touch-down; `Landing.time` is the `ground_impact` event
  time; `north`/`east` are where the member rests.
- A member on the rail never counts: events are only looked for in members flying at the start
  of the step.
- Events: `rail_exit`, `apogee` (Down velocity turns from up to down, bisected), `parachute_open`,
  `ground_impact`, and `burnout` (from `run_flight(burnout_time=...)`, filled from
  `motor.burn_time` by the scenario entry point). The log is sorted by time.
  `Event` has no payload, so the drogue and the main are told apart by order only.

## Parachute

Scenario block (additive, schema version stays 2, absent = ballistic):

```toml
[[recovery.parachutes]]          # drogue: at apogee plus 1.5 s
drag_coefficient = 0.8
area = 0.3
open_at = "apogee"
delay = 1.5

[[recovery.parachutes]]          # main: 150 m above the pad on the way down
drag_coefficient = 1.5
area = 2.0
open_at = "height"
height = 150.0
```

- Drag is `-1/2 rho (Cd S) |v_rel| v_rel` with `v_rel` against the moving air, so wind carries the
  rocket. It is added to the rocket's own drag; several open canopies add their `Cd S` (the drogue
  is not released at main opening). Opening is instant.
- A canopy opens at the refined event time: the step is cut there, and the rest is flown with it.
- Limits and edge cases (all tested): a `height` the member never passes downward (above the
  apogee, or below where it starts) never opens; an apogee `delay` longer than the rest of the
  fall never opens; several events in one coarse step are each located in the step.
- Not covered: opening shock, inflation, the canopy as a second body, a canopy released at main
  opening, a trigger by speed or by time from launch.

## Stiffness

Linearised rate `lambda = rho Cd S V / m`. RK4 is stable for `lambda dt < 2.8`.
Examples at the default 0.01 s step: 25 kg, CdS 1.5 at 30-150 m/s: `lambda dt` = 0.02-0.11;
at 400 m/s 0.29 (two pieces); 0.5 kg at 150 m/s 5.4 (plain RK4 would blow up, here 22 pieces).
A step with an open canopy is cut into equal pieces so `lambda dt <= 0.25`; the rate is read at
the start of the step, where `V` is largest. Beyond 10 000 pieces `ModelError("... too stiff
...")` is raised. A test compares 5 cases with the exact solution of `dv/dt = g - k v^2`
(rtol 1e-4), including a coarse 0.1 s grid.
Caveat: the piece count is the maximum over the live members of the ensemble, so a stiff member
in an ensemble is integrated with more pieces than the same member alone (slightly more accurate,
not bit-identical). Where no member needs cutting, ensemble and single runs are bit-identical.

## Known limits

- A free-flight member that starts at pad height without upward speed is never "above ground",
  so it is not landed (it can sink below ground). Starts on the rail are held by hold-down.
- An event in the same step as a rail release is looked for from the next step.
- Landing is the first crossing of pad height on the way down; flat terrain only.
- Existing tests changed by design: they read samples after the old fly-through of the ground;
  they now read before touch-down or use `landings`. The demo-flight regression numbers are
  checked at 1e-5 (they were interpolated). `tests/flight_helpers.py` got a `pos0` argument.

## Numbers

Landings of the demo scenario without a parachute, new minus old (old = linear interpolation):
step 0.1: time +2.5e-4 s, east +1.1e-3 m, speed +2.6e-3 m/s; step 0.02: +1.0e-5 s, +4.4e-5 m,
+1.1e-4 m/s; step 0.01: +3.4e-6 s, +1.5e-5 m, +3.5e-5 m/s. With an 8 m/s wind the differences
are of the same order or smaller. They fall with the square of the step: the old error.

Run time of the demo flight (default 120 s duration, 0.01 s step): ballistic 0.46 s (stops at
7.9 s, 794 samples); with a 1.5 x 0.5 m^2 canopy at apogee + 1 s: 0.70 s (stops at 10.7 s).
Previously the run integrated all 120 s.

Gates: full pytest 1020 passed, 6 skipped; ruff check and format clean; mypy only the known
`barrowman.py:96`.
