# Servo Lag Model — DECIDED (Phase 0.3)

**Decision: model the gimbal actuator as a first-order lag with time constant
tau between the controller command and the +/-5 deg clamp. Default
tau = 10.6 ms (15 Hz small-signal bandwidth). tau is a `Scenario` field;
tau = 0 is an exact passthrough that reproduces Phase 0.2 bit-for-bit.**

Signal chain is now: `delta_cmd` (controller) -> `delta_servo` (lagged) ->
`delta_act` (clamped). See [[phase-0-sim]], [[anti-windup]].

## Why first-order, and why these numbers
A hobby servo doesn't jump to the commanded angle — it slews toward it. The
simplest honest model of "can't move instantly" is one pole:

    d(delta_servo)/dt = (delta_cmd - delta_servo) / tau

tau = 1/(2*pi*f_bw). A 15 Hz servo -> tau = 1/(2*pi*15) = 10.6 ms. This is the
single knob; when we measure the real servo's step response we set tau to match.

**Discretization: exact, not Euler.** Held constant over one tick, the pole
solves exactly to `delta_servo += (1 - exp(-dt/tau)) * (delta_cmd - delta_servo)`.
At dt = 1 ms, tau = 10.6 ms, `dt/tau = 0.094` — Euler would be close, but the
exact form can never overshoot or go unstable for any tau, so there's no reason
to use the approximation. One fewer thing that can bite later.

## The result worth owning: lag erodes damping (the phase argument)
For commands slow vs tau, `delta_servo ~ delta_cmd - tau*d(delta_cmd)/dt` — the
delivered gimbal is the command shifted back in time by ~tau. Put the PD command
`delta_cmd = -Kp*theta - Kd*omega` through that shift:

    delta_servo ~ -Kp*theta - (Kd - tau*Kp)*omega + tau*Kd*alpha

The coefficient on -omega **is** the damping. The lag has swapped the design gain
Kd for an **effective damping gain**

    Kd_eff = Kd - tau*Kp.

Part of the proportional gain, delivered late, now acts as *negative* damping.
"Delay bad" is not the argument; **the angle correction arriving a moment too
late so it pushes when it should brake** is the argument.

With pole-placement gains (Kp = wn^2/k, Kd = 2*zeta*wn/k):

    Kd_eff = (2*zeta*wn - tau*wn^2)/k.

Medicine (2*zeta*wn) is linear in loop speed; poison (tau*wn^2) is quadratic.
They cross — all damping gone — at

    **wn_crit = 2*zeta/tau ~ 132 rad/s (21 Hz)** for zeta=0.7, tau=10.6 ms.

This is exact, not just the slow-command approximation: the true plant+servo loop
is 3rd order, `tau*s^3 + s^2 + 2*zeta*wn*s + wn^2 = 0`, and its Routh-Hurwitz
condition is precisely `2*zeta*wn > tau*wn^2`. Same threshold.

## Anti-windup interaction — two deliberate choices
The 0.2 anti-windup logic keys off saturation. With a lagging servo I had to be
precise about *which* signal is "saturated":

1. **`saturated` = the servo POSITION is past the clamp** (`delta_servo != delta_act`),
   not `delta_cmd != delta_act`. With lag, command and delivered differ on almost
   every tick just because the servo is still traveling; keying anti-windup off
   that would freeze/bleed the integrator during normal motion. Windup is about
   authority *discarded at the mechanical stop*, which is a property of the servo
   position, not the command. (tau=0 -> the two definitions coincide, 0.2 intact.)
2. **Back-calculation bleeds on `(delta_act - delta_servo)`**, not
   `(delta_act - delta_cmd)`. Same reason: bleed only for authority lost to the
   *clamp*, never for the servo merely lagging. Otherwise lag would inject a whole
   new feedback path active even in the linear regime.

## Findings (from `sim/servo_lag.py`)
- **Baseline wn=6 barely notices** (fig `0.3-baseline-lag.png`): damping erosion
  is only `tau*Kp/Kd = tau*wn/(2*zeta) = 4.5%`. Overshoot +0.454 -> +0.459 deg,
  settling essentially unchanged. Confirms the prediction, and *because* Ki=0 the
  integrator is idle — so the (tiny) change is pure phase lag, not windup.
- **Loop-speed ceiling** (fig `0.3-wn-sweep.png`): overshoot and settling climb
  with wn; simulated onset of a sustained (saturation-bounded) **limit cycle**
  at wn ~ 114 rad/s, just under the linear wn_crit = 132. Practical ceiling for
  <30% damping erosion: **wn <~ 40 rad/s**. This is the deliverable "max loop
  speed for this actuator."
- **Windup at theta0=30 barely worsens** (fig `0.3-windup-lag.png`): lag adds
  only ~11 ms of time-at-stop (112 -> 123 ms with conditional AW); overshoot
  unchanged. Milder than expected — at wn=6 the lag/windup coupling is 2nd order.
- **Envelope essentially unchanged at wn=6** (fig `0.3-envelope-lag.png`): the
  recoverable set loses ~0 points. Surprise vs the "shrinkage should be visible"
  expectation — but consistent: the envelope is saturation-limited (bang-bang
  arcs last hundreds of ms; the 10 ms servo is lost in the noise), and wn=6 is
  22x below wn_crit. Push the loop to the wn=40 ceiling and the lag *does* carve a
  visible band off the fast corner (fig `0.3-envelope-fast.png`).

**One-line takeaway:** at our design speed (wn=6) a 15 Hz servo is nearly free;
the servo only becomes the binding constraint if we try to make the loop fast,
and it caps us at wn ~ 40 rad/s well before the linear 132 rad/s stability edge.
