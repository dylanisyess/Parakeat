> [!important] Current interpretation — Phase 0.3 close-out, 2026-11-17
> The dated material further below is retained as history. This summary supersedes it wherever they differ. The full evidence is in [phase-0.3-validation](../phase-0.3-validation.md).

## Current model and scope

Keep the implemented first-order actuator model and the default clamp → lag ordering. It represents a firmware-limited target followed by a servo response; it is not a measured hardware identification. No gain, controller period or model structure changed during validation.

**Stability boundaries (unclipped PD, ζ = 0.7, τ = 10.6 ms).**

| Model | Boundary (rad/s) | Status |
|---|---|---|
| Continuous cubic τs³ + s² + 2ζω_n s + ω_n² | 132.0755 | analytic |
| Lumped τ + h/2, h = 1 ms | 126.1261 | approximation |
| Exact sampled, h = 1 ms ZOH | 116.2915 | **reproduced by the simulator**: Richardson 116.2898, −0.001 % |

The lumped rule misses most of the sampling-induced reduction. The sampled reduction is 15.78 rad/s against 5.95 predicted, **2.65×** (2.79× at h = 0.5 ms, 2.43× at 2 ms). The old "measured onset 128.6 at 1 ms, 116.4 at 2 ms" was plant-integrator bias; the correct values are 116.29 and 104.40.

**Numerical step.** The convergence study held the 1 kHz ZOH controller fixed and refined only the plant step. The simulator converges at first order to the exact sampled model. Coarse steps are *optimistic*: the sim's boundary is +19 % at dt = 1 ms and +8.4 % at 0.5 ms. Analysis runs now use dt = 31.25 µs (+0.48 % boundary bias). Near-boundary numbers are taken from Richardson extrapolation or the exact model.

**Damping crossover** (first order in ω_n·τ): lag erodes damping below ζ = 1/√2 and improves it above. At ζ = 0.7, ω_n = 6 the measured ζ_eff is 0.6983, a slight erosion matching the exact roots, and the baseline overshoot rises 1.19 %. A nearly unchanged baseline is not zero lag cost. The ~18 rad/s figure is a chosen pole-separation criterion, not a universal maximum or hardware gain recommendation.

**Settling is not stability.** Above the exact boundary, a 10° disturbance can end *inside* the 0.5° band while the gimbal keeps hitting the clamp. At ω_n = 120 the clamp was active on ~70 % of ticks with a ~0.07° attitude oscillation. Stability claims must come from unclipped growth rates or the exact sampled model, and actuator activity must be reported alongside attitude metrics.

**Anti-windup.** Firmware-clamp anti-windup remains the implemented choice. With lag, conditional-AW clamp time rises from 112.0 to 133.5 ms while near-rail time falls from 114.0 to 92.0 ms. The recoverable envelope (PID) loses 0.7 % of its grid with lag at ω_n = 6 but **15.2 %** at ω_n = 40 (previously reported as 11.0 % from a coarse 1 ms plant step). These envelope and windup experiments use PID; the PD cubic does not certify them.

Nonlinear periodic-orbit claims are **PROVISIONAL**; see [limit-cycles](limit-cycles.md).

## Historical decision note (superseded where identified above)

# Servo Lag Model — DECIDED (Phase 0.3)

**Decision: model the gimbal actuator as a first-order lag with time constant
tau between the controller and the servo. Default tau = 10.6 ms (15 Hz
small-signal bandwidth). tau is a `Scenario` field; tau = 0 is an exact
passthrough that reproduces Phase 0.2 bit-for-bit.**

> **This note was rewritten after review.** The first pass claimed the lag erodes
> damping by `tau*wn/(2*zeta)` (~4.5% at wn=6) and set a ceiling of wn ~ 40. Both
> were wrong — a dropped Taylor term. Everything below is checked against exact
> cubic roots and time-domain measurement. See "What the first pass got wrong."

Signal chain (default `servo_order = "clamp_then_lag"`):
`delta_raw` (controller) -> `delta_clamped` (+/-5 deg firmware limit) ->
`delta_servo` (first-order lag toward the clamped command) -> `delta_act`.
See [phase-0-sim](../build-log/phase-0-sim.md), [anti-windup](anti-windup.md).

## Why first-order, and why these numbers
A hobby servo slews toward the commanded angle; the simplest honest model of
"can't move instantly" is one pole:

    d(delta_servo)/dt = (delta_clamped - delta_servo) / tau,   tau = 1/(2*pi*f_bw)

15 Hz -> tau = 10.6 ms. One knob; set it to the measured step response later.

**Discretization: exact, not Euler.** Held constant over one tick the pole solves
to `delta_servo += (1 - exp(-dt/tau)) * (target - delta_servo)`, exact for any dt
(never overshoots). So the `dt <= tau/10` guard in `simulate()` is about the
plant/loop phase, not the servo. Default run margin is thin (dt=1 ms vs
tau/10 = 1.06 ms); the analysis sweeps use dt = 0.5 ms (margin 2.1x).

## The result worth owning: lag does NOT simply erode damping
Slow-command expansion `delta_servo ~ delta_cmd - tau*d(delta_cmd)/dt` on the PD
command `-Kp*theta - Kd*omega` gives THREE terms, not two:

    delta ~ -Kp*theta  - (Kd - tau*Kp)*omega  + tau*Kd*alpha
             spring       delayed-P = -damping    ~ theta_ddot

- Term 2, `-(Kd - tau*Kp)*omega`: the delayed proportional action arrives as
  *negative* damping. This is the erosion the first pass saw.
- **Term 3, `+tau*Kd*alpha`** (alpha = theta_ddot): proportional to angular
  ACCELERATION, so it moves to the left-hand side of the EoM as a **reduced
  effective inertia**. Lower inertia at fixed gains raises both wn AND zeta,
  partly cancelling term 2. *The first pass dropped this term.*

Netting both to first order in wn*tau:

    zeta_eff ~ zeta + wn*tau*(zeta^2 - 1/2)

The bracket flips sign at **zeta = 1/sqrt(2) ~ 0.707**:
- zeta < 0.707: lag **erodes** damping,
- zeta > 0.707: lag **IMPROVES** damping,
- zeta = 0.707: null.

**Our design zeta = 0.7 sits essentially on the crossover** — that, not "the
erosion happened to be small," is why the baseline is a null.

### Verified (measured, not eyeballed) — the headline, fig `0.3-zeta-sweep.png`
Damping measured from the logs by a Prony (linear-predictive) fit, at wn=6:

| zeta design | no-lag meas | lag meas | exact roots | effect |
|---|---|---|---|---|
| 0.50 | 0.500 | **0.482** | 0.482 | erodes |
| 0.70 | 0.701 | **0.699** | 0.698 | null   |
| 0.90 | 0.901 | **0.925** | 0.924 | **improves** |

At zeta = 0.9 a 15 Hz servo makes the loop BETTER damped. That is the surprise of
Phase 0.3.

### Formula validity — fig `0.3-zeta-eff-formulas.png`
Both closed forms are first order in wn*tau; good only while wn*tau << 1:
- naive `zeta - wn*tau/2`: wrong from the start (misses the inertia term); off by
  ~0.03 at wn=6.
- corrected `zeta + wn*tau*(zeta^2 - 1/2)`: matches exact roots to <0.004 at wn=6,
  but by wn=40 it is off by 0.29. **Past wn ~ 15, use exact cubic roots**
  (`servo_analysis.effective_modes`).

## The hard stability edge is exact (endpoint the first pass got right)
The plant+servo loop is 3rd order, `tau*s^3 + s^2 + 2*zeta*wn*s + wn^2 = 0`;
Routh-Hurwitz gives `2*zeta*wn > tau*wn^2`, i.e.

    **wn_crit = 2*zeta/tau ~ 132 rad/s** (zeta=0.7, tau=10.6 ms).

Verified as a scaling law (fig `0.3-wncrit-vs-invtau.png`): wn_crit vs 1/tau is a
line through the origin, slope 2*zeta (analytic 1.40; time-domain 1.44, +2.8% from
semi-implicit-Euler numerical damping). The old "Kd_eff = 0" argument lands on the
same wn_crit by luck — its endpoint is right, its degradation curve is wrong.

## Practical loop-speed ceiling — recomputed from exact roots, fig `0.3-wn-sweep.png`
Criteria and where each fails (zeta=0.7, tau=10.6 ms):
- **wn <~ 18 rad/s** — servo pole stays >= 3x the complex-pair magnitude, so the
  loop is still a recognizable, well-separated 2nd-order system. *Use this as the
  design ceiling.*
- **wn <~ 33 rad/s** — zeta_eff still >= 0.5, but the response is already a merged
  3rd-order one (servo pole and pair comparable).
- wn = 132 — zeta_eff = 0, hard instability.

The first pass's "wn ~ 40" came from the naive 30%-erosion formula. At wn=40 the
TRUE zeta_eff = 0.407 (42% erosion), wn_eff = 55, servo pole = -49: not 2nd order
at all. **Deliverable "max loop speed for this actuator": wn ~ 18 rad/s (~3 Hz).**

## The sub-wn_crit "limit-cycle onset" (~114) — what it really is
The first pass reported a sustained limit cycle at wn ~ 114 and guessed
subcritical. Two discriminating experiments (fig `0.3-onset-window.png`):
- **(a) delay** — the linear onset (tiny IC) tracks `2*zeta/(tau + dt_ctrl/2)`:
  measured 128.6 at dt_ctrl = 1 ms, 116.4 at 2 ms. The finite control rate shaves
  ~4 rad/s off wn_crit (132 -> ~128). Real but small.
- **(b) not subcritical** — below the boundary EVERY initial condition decays given
  time (at wn=120, a 15-deg step dies by ~25 s). The apparent 10-deg-step onset
  **climbs with the observation window**: 112 at 10 s, 121 at 20 s, 129 at 80 s ->
  wn_crit. The "114" is just the 10-s value: near wn_crit zeta_eff -> 0 so the
  (still stable) decay is slower than any finite window. A measurement artifact,
  not a bifurcation.

**Verdict:** neither of the review's two guesses is the whole story — it's a
finite-window artifact of vanishing zeta_eff, plus a small (~4 rad/s) genuine ZOH
delay term. Note `dt_plant = dt_ctrl = 1 ms` in Phase 0.2 (never separately
stated); `dt_ctrl` is now its own `Scenario` field.

## Anti-windup interaction — corrected keying
With `clamp_then_lag`, the servo chases the already-clamped command, so its state
never exceeds the rail — there is no windup hiding in the servo. Anti-windup keys
off the **firmware clamp**, a property of the command alone:

1. `saturated = (delta_raw != delta_clamped)` — the firmware limit is active.
   NOT `delta_act != delta_raw`: with lag those differ on nearly every ordinary
   tick just because the servo is travelling, which would false-trigger the logic.
2. Back-calculation bleeds on `(delta_clamped - delta_raw)/Tt` — authority the
   *firmware* threw away, never the servo lagging. (tau=0 -> identical to 0.2.)

`servo_order = "lag_then_clamp"` (mechanical hard stop) is available for
comparison; it puts a second windup integrator in the servo state and is NOT the
default, precisely so it can't contaminate the 0.2 anti-windup results.

## Windup at theta0=30 — fig `0.3-windup-lag.png` (clamp_then_lag)
The two saturation measures now diverge:
- **firmware-clamp time** (command beyond +/-5 deg; the windup driver) RISES with
  lag: 111.5 -> 133 ms (conditional AW), 152 -> 180 ms (none) — the late gimbal
  keeps theta higher longer, so the command stays clamped longer.
- **time actually at the rail** DROPS: 114 -> 91.5 ms — the servo reaches the stop
  late and leaves it late.
- overshoot: null with conditional AW (-0.00 both); +2.42 -> +2.86 deg without.
Windup is still mild at wn=6 (the lag/windup coupling is 2nd order in wn*tau).

## Envelope — fig `0.3-envelope-lag.png`, `0.3-envelope-fast.png`
At wn=6 the recoverable set barely moves: **2617 -> 2598 (-0.7%)**, a thin sliver
off the high-rate corner. The envelope is bang-bang / saturation limited (hundreds
of ms of arc swamp a 10 ms servo, and wn=6 is 22x below wn_crit), so this small
loss is expected — the review's "shrinkage should be visible" is only true once
the loop is fast. Push to the wn=40 ceiling and the lag carves off the fast corner:
**2617 -> 2330 (-11.0%)** (same-wn no-lag reference). Envelope cost is gated by
loop speed, like everything else in 0.3.

**One-line takeaway:** a first-order servo lag re-shapes damping around a
zeta = 1/sqrt(2) crossover (erodes below, improves above); our zeta=0.7 loop at
wn=6 is on the null and nearly free. The servo binds only if we speed the loop up,
and the honest design ceiling is wn ~ 18 rad/s — far below both the mistaken "40"
and the hard 132 rad/s edge.
