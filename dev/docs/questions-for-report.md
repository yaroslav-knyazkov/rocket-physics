# Questions to explain in the report

Side questions Yaroslav asked while building the library, with short answers. Raw material for the
LaTeX report: each one is something a reader will probably ask too. New questions go at the end.

## 1. Where does the point-mass rocket point?

It has no orientation of its own. After each step the rocket axis is set to the direction of its
velocity **through the air**: `x_r = unit(v - v_air)`. On the rail it is the rail direction.
The equation itself is the plain `m a = sum(F)` with vectors, so a disturbed thrust or any other
changed force is included automatically.

*Explain in the report:* what is lost (no angle of attack, no lift, no oscillation), and that the
rocket turns into the wind at once, where a real one needs time.

## 2. Why the velocity relative to the air?

Drag depends on how fast the air passes the rocket, not on the speed over the ground.

    v_rel = v - v_air            first the rocket
    v_air = omega x r + v_wind   then the air, from its own model

The rocket code never needs to know where `v_air` comes from.

## 3. Is `v_air = omega x r + v_wind` still right at the edge of the atmosphere? (2026-12-20)

**Question.** With no wind, the formula still gives a high `v_air` at the edge of the atmosphere.
Shouldn't it be 0 there?

**Answer.** The formula gives the velocity in the frame that does **not** rotate with the Earth (ECI).
Seen from there, the ground itself moves at 465 m/s at the equator, and the air moves with it.

| Seen from | Ground at the equator | Still air at 100 km |
|---|---|---|
| The ground (rotating frame) | 0 | 0 |
| Space (ECI) | 465 m/s | about 472 m/s |

So "the air stands still" and "the air moves at 472 m/s" are the same fact in two frames. The air is
carried along because it rubs against the ground and against the layers below; there is nothing in
space to hold it back. The motion does not fade to zero with height.

What does go to zero is the **density**. Drag is `1/2 rho v_rel^2 S C_D`, so it vanishes because `rho`
does, even though `v_air` does not. The formula may keep growing with `r`; multiplied by no air it has
no effect.

Where it really becomes inaccurate:
- **Upper atmosphere, above about 100 km:** strong real winds, often 100 m/s and more. The formula is
  still right, but `v_wind = 0` is not.
- **Exosphere, above about 500 to 1000 km:** the molecules hardly collide, so there is no common "air
  velocity" any more. The drag there is negligible for a sounding rocket.

Assuming an atmosphere that turns with the Earth is also the usual first model for satellite drag.

*Mistake to avoid:* using `v_air = 0` in ECI. At launch that would be a wind of 465 m/s on the pad.
In the flat-Earth model we use now, the axes are fixed to the ground, so `omega x r` does not appear and
`v_air = v_wind`.

## 4. Why can an air brake be an adapter outside the rocket? (2026-12-20)

The rocket gives its state, the brake returns the extra force:
`F = -q S_ref [C_D(M, alpha, ext) - C_D(M, alpha, 0)] v_hat`. The measured table already contains how
the brake disturbs the flow around the body, and the subtraction keeps that. If the rocket's own drag is
the `ext = 0` part of the same table, the sum is exactly the measured drag.

A reaction wheel returns no force, only a moment.

## 5. The brake algorithm is slower than the sensors. What then? (2026-12-20)

**Split the loops.** The sensors and the Kalman filter run fast and always hold the newest estimate. The
optimizer runs slowly and takes the newest estimate whenever it starts. It never works through old
samples. The brake keeps its last command until a new one comes.

## 6. When the algorithm finishes, the rocket is already somewhere else (2026-12-20)

1. **Start from the future:** predict the state at `t_k + L`, where `L` is the longest computing time,
   with the command that is active meanwhile, and optimize from there.
2. **Return a plan, not one number:** the optimizer gives a planned speed against height, and a simple
   fast controller corrects the brake: `ext = ext_plan(h) + K (v - v_plan(h))`.
3. **Always have an answer ready:** start from the last solution and stop at a time limit.

An alternative is a table `ext(h, v)` computed before the flight and only looked up on board.

*Explain in the report:* the delay of a control loop, and the apogee error against that delay.

## 7. How does a simulation handle different rates? (2026-12-20)

Every algorithm is a task with its own clock. The physics puts a time step exactly at each task start and
at each result, so no step contains a jump and the rates need not match. A result is computed from what
was known at its start and becomes visible `latency` seconds later. The latency is a chosen number, not
the computing time of the PC, so that the flight does not depend on the computer.

Design: `architecture-control.md`, sections J and K.

## 8. What is the difference between rate and delay? (2026-12-20)

**Rate:** how often an algorithm starts. **Delay** (latency): how long after its start the answer
arrives. They are independent:

| | Rate | Delay |
|---|---|---|
| Live video call over a bad connection | 30 pictures a second | each shows what happened 1 s ago |
| Photo sent once an hour, instantly | 1 per hour | none |

Example: the brake algorithm runs at 5 Hz with a delay of 0.15 s.

    starts at          0.00   0.20   0.40   s     (rate: every 0.20 s)
    answer arrives at  0.15   0.35   0.55   s     (delay: 0.15 s later)

A low rate means the command is updated rarely. A delay means every command is based on an old state.
If the delay is longer than the time between starts, some starts must be skipped on one processor, so
the delay then also limits the rate.

## Already on the to-do list for the report

Frames (why ECI, why NED at the pad), and going from 3D to 2D: states and aerodynamic coefficients.
See `backlog.md`.
