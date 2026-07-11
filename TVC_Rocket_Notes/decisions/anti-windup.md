# Anti-Windup Method — DECIDED (Phase 0.2)

**Decision: use conditional integration (integrator clamping) as the default
anti-windup. Back-calculation is implemented too, for comparison / later use.**

## The problem, stated precisely
The gimbal saturates at +/-5 deg. When the controller commands more than that,
`delta_act` flat-lines at the limit while `delta_cmd` keeps climbing. Two failures
follow, and they are separate things:

1. **Saturation invalidates the pole-placement design.** `Kp = wn^2/k`,
   `Kd = 2 zeta wn / k` come from matching a *linear* closed loop to a 2nd-order
   template. That match only holds while control torque = `T*L*sin(delta_cmd)`.
   Once clipped, the delivered torque is fixed at `T*L*sin(+/-5 deg)` regardless
   of error or rate — the feedback path is momentarily open. The zeta=0.7 I
   "designed" describes nothing during that interval. This is true even with
   Ki=0 (pure PD): the theta0=30 and wn=12 runs clip and no longer track the
   designed damping.

2. **Windup (only when there's an integrator).** While saturated, the actuator
   can't zero the error, so `e` keeps its sign and the integrator keeps
   accumulating `Ki*e*dt`. But that growth buys nothing — the output is already
   clipped, so the extra integral is invisible to the plant. It only shows up
   *later*: once the error finally reverses, the bloated integrator has to be
   "unwound" before the command comes off the limit, and the vehicle sails past
   the target. That's the overshoot.

## The two fixes and the tradeoff
- **Conditional integration (clamping):** freeze the integrator whenever it's
  saturated AND integrating would push `delta_cmd` deeper into the same limit
  (`sign(e) == sign(delta_cmd)`). Still integrate when saturated but the error
  wants to pull *out* of the limit.
  - + Zero extra tuning parameters. Provably can't wind up. Trivial to reason about.
  - - Binary on/off; the recovery can be slightly less smooth than back-calc.
- **Back-calculation (tracking):** always integrate, but add a term
  `(delta_act - delta_cmd)/Tt` that bleeds the integrator toward the value which
  keeps the command right at the limit. Zero when unsaturated.
  - + Smooth, degrades gracefully, standard in flight controllers.
  - - Introduces a tracking time constant `Tt` to tune (another knob to justify).

## Why conditional, for now
It has no free parameter to defend, and for a control loop I have to be able to
re-derive and *own* (not just possess), "freeze the integrator when pushing into
a wall" is a one-sentence mechanism I fully understand. Back-calculation is the
better long-term answer once I'm tuning `Tt` deliberately (e.g. alongside LQI) —
so it's coded and ready, just not the default.

## Evidence (from `sim/pitch_1dof.py`)
- theta0=30, +0.2 N*m bias, Ki=0.3: overshoot +2.41 deg -> 0.00 deg with AW.
- theta0=60 (saturated far longer): overshoot **+18.9 deg -> +2.1 deg**,
  settling 3.0 s -> 1.4 s. This is where anti-windup stops being cosmetic.

See [[phase-0-sim]]. Related: [[control-theory]] (write up saturation/windup
in my own words). Next: this interacts with servo lag (Phase 0.3) — a slow servo
is another way the *delivered* gimbal lags the *commanded* one.
