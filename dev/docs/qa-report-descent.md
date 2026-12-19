## Кратко (RU)

- Вердикт: ядро работает (остановка на земле, бисекция касания, истинная скорость удара, события, парашют против движущегося воздуха; независимая проверка solve_ivp через `api.run_simulation` сходится: посадка 1e-3 с, 1 см, 2e-4 м/с). Участок до касания совпадает со старым кодом (1e-13 при шаге 0.01), ослабление регрессии 1e-8 -> 1e-5 оправдано (старая линейная интерполяция), хотя 1e-5 с запасом ~10x.
- Найдено 5 дефектов (0 blocker, 3 major, 2 minor) + 4 замечания. Все major требуют крайних, но достижимых условий:
  - D1 major: два парашюта на одной высоте -> открывается только один (молча).
  - D2 major: события в шаге схода с рельса не ищутся (короткий "прыжок" проваливается под землю; апогей в этом шаге теряется, апогейный парашют не открывается).
  - D3 major: открытие из покоя в воздухе на крупном шаге: жёсткость считается при V=0, взрыв (скорость удара 3e7 м/с) вместо устойчивости или отказа.
  - D4 minor: публичная `metrics.impact.impact()` на остановленной траектории даёт скорость 0 и время сетки.
  - D5 minor: свободный член в покое на высоте площадки проваливается сквозь землю (известный лимит; через сценарий недостижим).
- Тесты: `tests/unit/test_qa_descent.py` (11 проходят + 6 xfail strict для дефектов). Полный прогон см. ниже.

# QA report: descent (ground stop, flight events, simplified parachute)

Branch `wt/descent`, commit `ea6e464`. Python: stage4-aero venv, `PYTHONPATH` = descent `src`
(`rocket_physics.__file__` verified under the descent worktree). Old code for comparison:
main repo `src` (pre-change).

## Verdict

Acceptance criteria met for the main paths; **3 major defects (D1-D3) and 2 minors (D4, D5) are
open**. None blocks the demo/scenario path (the scenario entry point always starts on the rail,
at 10 ms steps, with real masses). The majors are silent wrong results on valid input, so they
should be fixed or refused before the optimizer starts sweeping weak/odd designs.

## Defects

| ID | Sev | Summary |
|----|-----|---------|
| D1 | major | Two canopies at the same `height`: only the first opens, the second is dropped silently |
| D2 | major | Events in the step of a rail release are not looked for: hop within the step is a fall through the ground; an apogee there is lost, so an apogee canopy never opens |
| D3 | major | Opening from rest in the air on a coarse step: stiffness is read at V = 0, so no cutting, RK4 blows up silently (impact speed 3.2e7 m/s) |
| D4 | minor | `metrics.impact.impact()` on a stopped trajectory reports speed 0 and the next grid time (stale doc, public function) |
| D5 | minor | A free member at pad height with no upward speed is never landed and sinks without limit (documented limit, silent) |

### D1 - equal-height canopies (major)
Cause: after the first canopy opens at height `h`, the member state is at the bisected
`height <= h`; the second canopy's `before = height > h` is false at that state, so its crossing is
never seen (`march.py::_canopy_crossing`, `_first_event`).
Repro:
```python
same = [Parachute(drag_coefficient=1.0, area=1.0, open_at="height", height=150.0)] * 2
# free member from 400 m up at 200 m/s, vacuum-like constants as in tests/unit/test_qa_descent.py
events -> apogee, parachute_open (ONE), ground_impact; landing speed 20.49 = single canopy
```
Expected: two `parachute_open` at the same time, drags add. Distinct heights work (different
heights in one step are tested by the developer). Two canopies at apogee work.
Test: `test_two_canopies_at_the_same_height_both_open` (xfail strict).

### D2 - release step is blind (major)
`_step` computes `flying` before the rail release, so a released member has no event search until
the next step (developer-stated limit). Consequences, all reproduced:
1. Hop that lands inside the release step (rail exit at 0.03 m/s, `rail_length=1e-5`, dt 0.01):
   only `rail_exit`; `landings == (None,)`; the member is at height -1.21 m after 0.5 s and keeps
   falling (run goes to the end of the grid). "never below the ground" violated.
2. Apogee in the release step, landing later (speed0 0.5 m/s, `rail_length=5e-4`, dt 0.1, apogee
   canopy): events `rail_exit`, `ground_impact` only; no `apogee`, no `parachute_open`: the
   apogee-triggered canopy never opens and the member lands ballistically, silently. Apogee can
   never be detected afterwards (the crossing needs `v_down < 0` at a step start).
Likelihood: needs a weak launch (exit speed of the order of g*dt: below ~0.1 m/s at 0.01 s, below
~1 m/s at 0.1 s). Realistic for failed designs in an optimiser sweep; not for the demo.
Also noted: rail exit itself is judged on the end-of-step travel only, so on a step so coarse that a
member rises and falls back inside it, it is "slid back" and never exits (pre-existing, same in old
code; for dt 0.1 and speed0 0.1 m/s the member stays on the rail with no event).
Tests: `test_a_hop_off_the_rail_...`, `test_an_apogee_in_the_release_step_...` (xfail strict).

### D3 - stiffness read at V = 0 (major)
`_pieces` takes the rate `rho CdS V / m` from the start of the step ("where V is largest"). That
holds for a decay after opening at speed, not for an opening at rest relative to the air (apogee in
calm air, delay 0): V = 0 -> one piece, while gravity makes V grow during the step.
Repro: 0.5 kg, CdS = 10 m^2, up 100 m/s, canopy at apogee, grid step 1.0 s -> `ground_impact` with
`speed = 3.2e7` m/s and no error (terminal speed 0.9 m/s). At 0.5 s the run raised "too stiff:
19385 pieces" only because of the blown-up state; 0.2 s and below were fine.
Threshold: `rho CdS g dt^2 / m > ~2.8` (e.g. 1 kg, CdS 0.5: dt > 0.7 s). Violates "stiff openings
stable or refused with a clear error" and the doc claim in `parachute.tex`. Fix idea: evaluate
the rate at the end of the step too (or at `V + g dt`), or cap by the terminal speed.
Test: `test_a_canopy_opened_from_rest_in_the_air_on_a_coarse_step_is_stable_or_refused` (xfail).

### D4 - public `metrics.impact.impact()` (minor)
It is no longer used by `run_flight` (landings are built from the bisected data) but is public
and its docstring still says "the run is not stopped at impact". On a stopped trajectory the
crossing is found at the rest sample, so for the demo flight: `time = 7.93` (grid), `speed = 0.0`
vs `Landing(time=7.92499, speed=33.4498)`. Consumers must use `result.landings`; the helper
should be removed, reworked or documented. Test: `test_the_public_impact_metric_...` (xfail).

### D5 - free member at pad height (minor)
Known limit, confirmed: a member at height exactly 0 with `v_down >= 0` and `rail_length=None`
(only possible through `run_flight`; the scenario always starts on the rail) is never landed;
after 2 s at rest it is at -19.6 m. Silent. Suggested: treat height <= 0 with `v_down >= 0` at the
start as landed at t = 0, or raise `ConfigError`. A start below ground (height < 0) behaves the
same (no error). Upward starts from the pad are fine (apogee splits the step, then the descent
crossing is seen). Test: `test_a_free_member_at_rest_on_the_pad_...` (xfail).

## Observations (not defects of this stage)

- O1 pre-existing, first-order ascent error: with the demo-like scenario the apogee time and
  landing differ from a DOP853 reference linearly in the step (apogee -3.3e-4 s at 0.01 s; -3.3e-3
  at 0.1 s; landing -5e-4 s at 0.01). The same numbers come from the old code (pre-touchdown
  samples are equal). Likely the `LinearBurnMass` window `t <= burn_time` (inclusive) letting RK4's
  last stage burn one extra `mdot*dt/6`: the final mass is `dry - 4.2e-4 kg` at 0.01 s (below dry
  mass). Not verified as the sole cause. Worth a backlog item; it dominates the new landing error
  (new minus converged: 2.4e-6 s at 0.01 s, linear in dt).
- O2 `Trajectory.flight_path_angle` is NaN at the rest samples after touch-down (speed 0), in
  addition to t = 0. Consumers using nanmax/nanmean are fine; a plain max is not.
- O3 `metrics['apogee_time']` / `apogee` are sample-based (4.44 s) while the `apogee` event is
  refined (4.43765 s); two different answers for the same quantity.
- O4 an ensemble `burnout` event is emitted for a member that landed before burnout (after its
  `ground_impact`), because it is added per member whenever burnout is before the end of the run.
  Cosmetic.
- O5 `parachute.tex` still opens the subsection with "The motor is spent, F_thrust = 0", but the
  code allows a canopy to open during the burn (tested: stable, events in order).

## Probe 1: the changed existing tests

Compared the new code with the old (main `src`) on the demo scenario, 3 members, steps 0.1 / 0.02 /
0.01, before touch-down:

| step | max abs state difference before touch-down | landing time new-old |
|------|-------|-------|
| 0.1  | 1.2e-8 | +2.5e-4 s |
| 0.02 | 2.1e-12 | +1.0e-5 s |
| 0.01 | 7.5e-14 | +3.4e-6 s |

The ascent is not bit-identical because the step containing the apogee (and the rail release) is cut
and flown as two RK4 pieces (truncation O(dt^5)). Apogee metric and rail exit speed agree with the
old code to 1e-15. Converging the step (0.01, 0.004, 0.002, 0.001) both old and new land at
t = 7.924992187/8; the old one is the one that carried the interpolation error (-5.6e-6 s at 0.01
against -2.4e-6 s new), so loosening the frozen landing check is justified. Actual deviation at
0.01 s: time 4.3e-7, speed 1.1e-6, range 5.2e-7 relative: the 1e-5 tolerance has ~10x slack, a
tolerance of 2e-6 would still pass. The apogee, rail exit speed checks stay at 1e-8, so an ascent
or apogee regression is still caught. Changes in `test_flight.py` (read before touch-down, `pos0`
helper, `landings` for speed at terminal speed) are consistent with the new rest state.
Guard test: `test_the_ascent_of_the_demo_flight_is_what_the_previous_code_gave` (1e-12 on frozen
old values).

## Probe 2: independent solve_ivp, end to end through `api.run_simulation`

Scenario dict: demo rocket, ISA air, profile wind (3-15 m/s, direction varies with height), 84 deg
rail, thrust x6, drogue (CdS 0.24) at apogee + 1 s, main (CdS 2.25) at 150 m. Reference: DOP853
rtol 1e-12, own rail phase, events by root finding, ISA from the library.

| step | quantity | library - reference |
|------|----------|---------------------|
| 0.01 | rail exit | 1e-6 s |
| 0.01 | apogee | -3.3e-4 s (O1) |
| 0.01 | drogue = apogee + delay | exact (1e-9) |
| 0.01 | main opening | +1e-5 s |
| 0.01 | landing time / north / east / speed | +1.1e-3 s / -2e-3 m / +1e-2 m / -2.1e-4 m/s |
| 0.1  | landing time / east / speed | +1.1e-2 s / +0.12 m / -2.1e-3 m/s |

Also run with zero wind and without canopies (landing 5e-4 s early, linear in dt, O1): consistent.
Landing is at 104.26 s, 6.5 m/s under two canopies; 33.9 s, 108.6 m/s ballistic. Test:
`test_a_two_canopy_flight_in_isa_air_and_a_sheared_wind_matches_solve_ivp_end_to_end`.

## Probe 3: edge cases

| Case | Result |
|------|--------|
| Apogee while the motor burns; canopy opening during the burn (delay 0) | OK: events apogee, parachute_open, burnout, ground_impact in time order, finite |
| Several canopies: two at apogee | OK, same time, drags add (test) |
| Several canopies: equal heights | D1 |
| Steps longer than the flight (vacuum throw, dt up to 100 s) | OK: apogee and touch-down exact |
| Giant step with real drag (dt >= 50 s) | explicit RK4 instability of the model itself (no event found); not a defect of this stage |
| Launch at t = 0 from pad height with upward speed | OK (landing found after the apogee cut) |
| Launch at pad height at rest / v_down >= 0 | D5 |
| Hop inside release step | D2 |
| Run ends before landing | OK: no impact, no landing, burnout after the end not logged |
| Held on the rail while another member lands | OK: held member has no landing, run continues |
| Ensemble with stiff member vs single runs | not bit-identical, quantified: heavy member differs by 8e-8 m (Down), 1e-7 m/s, 2.6e-9 s landing, 6e-12 m/s impact speed; the light (stiff) member is bit-identical |
| Per-step random `extra_forces` with canopy cuts | OK: agrees with step-by-step solve_ivp to 3e-6 s / 2e-6 m (force held constant over a cut step) |
| Zero vs strong wind | OK: the cross-check was run with and without the wind profile, both agree with the reference to the same tolerance |

## Probe 4: developer-stated limits

- Free member at pad height without upward speed: sinks silently (D5, minor; unreachable via the
  scenario).
- Event in the step of a rail release: can lose an apogee and a landing (D2, major).

## Probe 5: result consumers

`metrics/flight.py` and `metrics/impact.py` are the only consumers in `src` (`presentation/` and
`optimizations/` are empty stubs). `flight.apogee`/`apogee_time`, `apogee_above_ground` work on a
shorter trajectory and on rest samples (no sample is below the pad: min altitude 100.0).
`impact()` is wrong on stopped trajectories (D4). Nothing in `src` assumes `len(t) == len(t_grid)`;
`Trajectory.aux` arrays are shortened consistently (test).

## Test results

- `tests/unit/test_qa_descent.py`: 11 passed, 6 xfailed (strict, D1, D2 x2, D3, D4, D5); ruff check
  and format clean on the file.
- Full `pytest` (default markers): 1031 passed, 6 skipped, 6 xfailed in 243 s (the developer's 1020
  plus the 11 new passing tests). When a defect is fixed its xfail test turns red (strict) and the
  marker must be removed with the fix.
