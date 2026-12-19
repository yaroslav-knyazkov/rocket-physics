## Кратко (RU)

- **Раунд 2 (перепроверка D1-D5): D1-D5 исправлены, подтверждено на других числах; блокеров и major нет.** Шесть бывших xfail-тестов сохранили утверждения (в диффе удалены только декораторы). Новые механизмы устояли: группировка событий в окне 1e-11 с (зазоры 5e-12 и 2e-11, до 3 парашютов, посадка/апогей/высота), перезапуск шага при жёсткости (легкое тело 0.2 кг, штиль и ветер 40 м/с, случайная сила по шагам: совпадение с solve_ivp 1e-5..1e-7), демо-полёт и сценарий с ветром и двумя куполами бит-в-бит как раньше, время демо не изменилось (0.47 с).
- Найдено 2 новых minor: D6 (горизонтальная направляющая `rail_elevation = 0` разрешена конфигом: ракета после схода «замораживается» на высоте площадки с нулевой скоростью, посадки нет) и D7 (`impact()` на остановленной траектории: ошибка скорости 15% при куполе, раскрывшемся за 3 м до земли на шаге 0.1; при <3 летящих отсчётов десятки процентов; посадка в первом же шаге с площадки даёт NaN). Плюс замечания: ложный отказ «too stiff» с абсурдным числом кусков при раскрытии из покоя на очень крупном шаге (отказ допустим по критерию, но сообщение вводит в заблуждение).
- Тесты: `tests/unit/test_qa_descent.py` 30 passed + 2 xfailed (strict, D6, D7); +10 новых тестов, ~13 с. Полный прогон: 1050 passed, 6 skipped, 2 xfailed; ruff чисто.
- Ниже — отчёт первого раунда (его вердикт заменён раундом 2).

- Вердикт раунда 1: ядро работает (остановка на земле, бисекция касания, истинная скорость удара, события, парашют против движущегося воздуха; независимая проверка solve_ivp через `api.run_simulation` сходится: посадка 1e-3 с, 1 см, 2e-4 м/с). Участок до касания совпадает со старым кодом (1e-13 при шаге 0.01), ослабление регрессии 1e-8 -> 1e-5 оправдано (старая линейная интерполяция), хотя 1e-5 с запасом ~10x.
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

---

# Round 2: recheck of the fixes (commit 718fee1, branch wt/descent)

## Verdict (round 2)

**D1-D5 are fixed. No blocker, no major.** Two new minors (D6, D7) and a few observations. The
descent work can go to security/merge; D6/D7 may go to the backlog (D6 should at least be refused
with a clear error or documented).

## 2.1 The six former xfail tests

`git diff HEAD~1 HEAD -- tests/unit/test_qa_descent.py`: for the six tests (D1, D2 x2, D3, D4, D5)
only the `@pytest.mark.xfail` decorators are removed; bodies and assertions are byte-identical
(the docstring of the module header was reworded). Repro with other numbers:

| Defect | Own repro | Result |
|--------|-----------|--------|
| D1 | 3 canopies (CdS 0.7) at 80 m, 150 m/s up from 500 m | one apogee, three `parachute_open`, one impact, speed 14.12 |
| D1 | 2 height canopies 0 / 5e-12 / 9e-12 / 1.1e-11 / 2e-11 / 1e-9 s apart, steps 0.01 / 0.5 / 3 | both open once, right order, never lost (landing speed varies smoothly with the gap) |
| D2 | rail exit, apogee, apogee canopy, height canopy, touch-down, 1 kg, 0.5 m/s, `rail_length 1e-5` | 5 events in order; against DOP853/Radau reference landing 1e-7 s (steps 0.1 and 0.02 agree 1e-7), min altitude = pad |
| D2 | 5 kg, thrust pulse, `rail_length` 0.02..0.05, step 1.0 | rail exit, apogee, canopy, impact all in the first step, ordered, never below ground |
| D3 | 0.2 kg CdS 5, 0.1 kg CdS 2, 0.05 kg CdS 3, 60 m/s wind, calm and 25-60 m/s wind, steps 0.1 / 0.3 / 1.0 | landing time/east/speed vs Radau: 1e-6 s .. 1e-9 s, 2e-6 m, 1e-14 m/s |
| D4 | ballistic, steps 0.01 / 0.1 / 0.5 / 1.0 | impact() vs landings: time 2e-9 / 5e-7 / 1.3e-4 / 2e-3 s, speed 1.6e-5 / 5e-4 / 2.3e-2 / 0.16 m/s (relative 2e-7 .. 2e-3) |
| D5 | rest member on the pad, 3 kg, 1 s | altitude min = pad; no landing (held) |

## 2.2 Attack on the new mechanisms

- **Grouping (1e-11 s).** Loss, reordering, double application, infinite loop: none found. Checked:
  gaps 0..1e-9 s at three step sizes; triple coincidence (apogee canopy with delay, height canopy,
  canopy at 1e-9 m = touch-down) logs the canopies before `ground_impact` once each; canopy at
  exactly the apogee height opens 3e-7 s after the apogee (not at it; harmless); height-0 canopy is
  rejected by the schema (`height > 0`). Reasoning: bisection overshoot is <= 1e-12 s, the window
  1e-11 s, so an event just outside the window is still ahead of the state; every event flips its
  own once-flag (`apogee_seen`, canopy open, `landed`), so the `while` cannot spin.
- **Release step flown free.** Release + apogee + canopy + landing in one step reproduced (see
  2.1). Physically a release plus a landing in one step needs the thrust direction (rail axis vs
  velocity) or a pulse to differ between the rail-phase estimate and the free flight, because the
  rail estimate uses no canopy: the structural test uses a thrust pulse. Quantitative comparison on
  such a coarse step is meaningless (RK4 samples the pulse at 3 times), so the test is structural.
  The old limit stays: a hop up and down the rail inside one step is a slide back with no event
  (documented).
- **Stiffness restart.** No state leak: `_free_step` mutates nothing (events and deployment are
  only changed by `apply`), thrust/mass/extra forces are pure in `(t, step)`. Light 0.2 kg body,
  CdS 5, opening from rest, calm and 40 m/s wind, steps 0.3 and 1.0 s, per-step random force:
  match Radau to <= 2e-6 s / 2e-6 m (test); repeat runs identical; exactly one apogee, one open,
  one impact. Runtime is the cost: 2-6 s for a 100+ s flight at 0.1-1 s steps (many pieces).
- **Observation M1 (false refusal).** Same light bodies with a very coarse step (0.2 kg, CdS 5,
  step 1.0 s; 5 kg, CdS 3, step 3 s) give `ModelError: ... would need 2374849387 pieces`, although
  the same body is integrated fine at 0.3 s and a few hundred pieces would do. The count is read
  off the blown-up first attempt instead of doubling. The refusal is allowed by the acceptance
  criterion (stable or refused), so not a defect; the message is misleading, a backlog item
  (cap the estimate to the doubled count or say "step too coarse").

## 2.3 The "held on the ground" rule

- Normal launch is not altered: demo flight and the end-to-end scenario identical to the previous
  commit to the last digit (see 2.5); rail launches at 0.5, 3, 10 and 84 degrees fly and land
  normally; vacuum throws with grid steps exactly commensurate with the flight time (48 combos,
  landing exactly at a grid sample) all land correctly, none held.
- Launch from the pad with slowly rising thrust (ramp through the weight at 2 s, 4 kg): lift-off
  one step after the thrust beats the weight (steps 0.01 / 0.1 / 0.5: lift-off sample 2.01 / 2.1 /
  2.5 s), apogee 11.41 / 11.11 / 9.81 m against 11.44 m (DOP853, floor constraint). So the rule
  delays/cuts the launch by up to one step (error first order in the step, 0.3% at 0.01 s,
  3% at 0.1 s, 14% at 0.5 s). Observation O6, only reachable without a rail.
- **D6 (minor):** `rail_elevation = 0` is allowed by `config/site.py` (`ge=0.0`). A member released
  from a horizontal rail has height 0 and `v_down = 0`, so it is "grounded": velocity is zeroed
  and it never moves again nor lands (40 N horizontal thrust on 2 kg for 2 s: at 1.0 m, speed 0,
  run to the end of the grid, no `ground_impact`). From 0.5 degrees up it works. Silent. Same for
  any member on the ground with horizontal speed and `v_down >= 0`. Fix idea: hold only when the
  horizontal speed is also zero (otherwise land at once), or refuse elevation 0. Test (xfail
  strict): `test_a_member_leaving_a_horizontal_rail_is_not_frozen_at_the_end_of_it`.
- Side wind or horizontal thrust on a member resting on the ground: the member is held (no sliding
  along the ground); consistent with "friction holds it", but nothing in the docs says so.

## 2.4 `metrics.impact.impact()` against `result.landings`

| Case | Result |
|------|--------|
| ballistic, drag or not, steps 0.01..1.0 | time 1e-9..1.5e-2 s, speed 2e-7..2e-3 relative (test: 1e-3 at 0.01 and 0.5 s) |
| canopy at 20 m | speed 1e-4 relative at 0.01 s, 3% at 0.1 s |
| canopy at 3 m | 2.5e-4 at 0.01 s, **15% at 0.1 s** |
| canopy at 0.5 m | **2.4%** at 0.01 and 0.1 s |
| horizontal speed, steps 0.01 / 0.2 / 1.0 | 2e-5 / 3e-3 / 2e-2 relative |
| descent from 1-30 m, step 0.05..1.0 | 1e-4 at 0.05 s; with 2 flying samples (step 0.5): 0.17-0.4 s and 15-30% off |
| hop in the first step from the pad (2 samples: pad + rest) | `landed = False`, NaN, while `landings` says landed |
| apogee in the last two flying samples (0.3 m/s hop, step 0.05) | speed 0.08 against 0.30 |

**D7 (minor).** The extrapolation is a parabola of the height plus a linear speed: it cannot see a
canopy that opened in the last samples nor the V-shape of |v| near an apogee, and with fewer than
3 flying samples it is off by tens of percent. The code comment/doc says "agrees to ~1e-3", which
is true for the demo flight only. `result.landings` is exact and the doc already points to it;
suggest the docstring says "about 1e-3 for a ballistic fall on a fine grid; use `landings`" or the
helper takes the touch-down from the result. Test (xfail strict):
`test_the_impact_metric_of_a_stopped_run_follows_a_canopy_opened_just_before_touchdown`. The NaN
for a hop inside the first step comes from the pre-existing rule that the member must first rise
above its first sample; mentioned, not filed.

## 2.5 Regression and timing

Previous commit (HEAD~1 src exported read-only from git) against the fix, same machine:

| Case | Previous | Fix |
|------|----------|-----|
| demo flight, ballistic: landing | 7.924989989854512 s, east 28.305069743533167, speed 33.44982705464614 | identical to all digits |
| demo flight, ballistic: run time | 0.46-0.58 s | 0.46-0.48 s |
| demo with drogue (CdS 0.24) + main 150 m: events and landing | impact 8.9038 s, 17.778 m/s (main never opens: apogee below 150 m) | identical |
| end-to-end scenario (wind, rail 84 deg, drogue + main): landing | 104.258273030516 s, 127.126 N, 860.200 E, 6.4946 m/s | identical to all digits; events 0.2354, 2.0, 15.0064, 16.0064, 78.4213, 104.2583 |
| end-to-end run time | 12.1 s | 13.2 s (noise level; one run each) |

The report values of round 1 (landing 7.92499 s, 33.4498 m/s; 104.26 s, 6.5 m/s) are reproduced.

## 2.6 Tests added in round 2

`tests/unit/test_qa_descent.py` (+10 cases, ~13 s): grouping at 5e-12 and 2e-11 s (x2),
release+apogee+canopy+touch-down in one 1 s step, light body opening from rest in calm air and in a
40 m/s wind against Radau (x2), restarted stiff step with a per-step random force against
step-by-step solve_ivp, ballistic `impact()` against `landings`; two xfail strict (D6, D7).

## 2.7 Test results (round 2)

- `tests/unit/test_qa_descent.py`: 30 passed, 2 xfailed (strict: D6, D7); ruff check clean, ruff
  format applied to the file.
- Full `pytest` (default markers, one run at the end, -qq progress counted): 1050 passed, 6
  skipped, 2 xfailed (D6, D7), no failures. No leftover processes.
