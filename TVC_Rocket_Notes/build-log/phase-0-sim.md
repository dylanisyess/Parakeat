# Phase 0 — Simulation & Control Design (Build Log)

Rough, running notes while building the sim. Messy is fine — this is the private draft. Clean versions graduate to the repo later.

## Goal of Phase 0
A controller that holds and tracks commanded attitude in simulation despite noise, actuator limits, and a burning-motor disturbance. **If it won't stabilize in sim, it won't fly.**

## The plan (smallest-first)
1. [ ] Single-axis (pitch only) rigid-body dynamics + gimbaled thrust → torque
2. [ ] Plain PID holding a commanded pitch angle, no noise/limits yet
3. [ ] Plot pitch vs. time recovering from a disturbance ← first "it holds level" moment
4. [ ] Add realism: real thrust curve, ±5° gimbal limit, servo bandwidth (~13–25 Hz), IMU noise
5. [ ] Second axis (yaw)
6. [ ] Move PID → LQR/LQI
7. [ ] State estimator (complementary filter, then Kalman)

## Environment / setup notes
- Language: Python (planned)
- (record: libraries used, how to run the sim, where the file lives)

## Log

### 2026-07-11 — Phase 0.2: gimbal saturation + anti-windup
- Refactored `sim/pitch_1dof.py`: scenarios are now a `Scenario` dataclass
  (theta0, omega0, gains via wn/zeta, Ki, bias, gimbal limit, antiwindup mode).
  `simulate()` returns history dicts; plotting/diagnostics are decoupled.
- Log **delta_cmd** (what controller asked) vs **delta_act** (clamped to +/-5 deg)
  separately — the gap is exactly when the loop is saturated / effectively open.
- Enforced +/-5 deg clamp. Regression guard asserts the theta0=10 PD baseline is
  untouched (peak cmd 2.61 deg, never clips, settles to ~0).
- Saturation provoked: theta0=30 (cmd 7.84 deg) and high-gain wn=12 (cmd 10.45 deg).
  Both clip; both still recover here, but the designed zeta=0.7 response is a
  fiction while clipped (see decisions/anti-windup note).
- Windup demo: theta0=30 + 0.2 N*m bias + Ki=0.3, no anti-windup.
  **Finding:** at theta0=30 the extra overshoot is only ~1 deg (saturated ~150 ms).
  Windup severity scales with time-in-saturation — at theta0=60 it overshoots to
  **-18.9 deg**. Added a severe case so the before/after is unmistakable.
- Anti-windup: picked **conditional integration** (freeze integrator when
  saturated AND error pushes deeper). Also implemented back-calculation for
  comparison. theta0=60: overshoot -18.9 -> -2.1 deg, settle 3.0 -> 1.4 s.
- Figures: `figures/phase02_saturation.png`, `phase02_windup.png`,
  `phase02_windup_severe.png`. Run: `python sim/pitch_1dof.py`.
- TODO for me: write the control-theory learning-log entry on saturation/windup
  in my own words before moving to servo lag (Phase 0.3).

### 2026-07-19 — Phase 0.2 wrap: recoverable-envelope map
- `sim/recoverable_envelope.py`: 61x61 sweep of (theta0 0..60 deg, omega0
  -150..+150 deg/s), PID + conditional anti-windup, +/-5 deg clamp, no bias.
  RECOVERED = |theta|<2 deg held for the final 0.3 s, achieved by t=2.5 s,
  never exceeding 45 deg. Reuses `simulate()` directly — one control-loop
  implementation in the repo. Regression-guarded: (10 deg, 0) must be RECOVERED.
- Figure: `figures/0.2_recoverable_envelope.png`. 2617/3721 (70%) recovered.
- **Boundary shape finding:** the upper-right failure edge is the torque-limited
  bang-bang stopping parabola omega0 = sqrt(2*alpha_max*(45-theta0)) with
  alpha_max = k*sin(5 deg) ~ 689 deg/s^2 (measured +140 @ 30 deg vs 144
  predicted; +80 @ 40 deg vs 83). The saturated PID is near-time-optimal
  because railing the command IS bang-bang.
- **Not symmetric in omega0** for theta0>0 (positive rate adds to the angle you
  must arrest before 45 deg; negative rate helps). Symmetric only at theta0=0,
  as the dynamics' (theta,omega) -> (-theta,-omega) symmetry requires.
- Caveat to remember: the vertical wall at theta0=45 is DEFINITIONAL (start
  already exceeds the departure limit), not dynamics. Negative-omega0 failures
  would start near -sqrt(2*689*45) ~ -250 deg/s — outside the swept range,
  so the bottom edge of the map shows no failures. The 2.5 s burn-window
  constraint never binds inside this grid; the 45-deg limit always fails first.

### 2026-07-20 — Phase 0.3: first-order servo lag
- Added a servo pole between controller and clamp in `simulate()`:
  `delta_cmd -> delta_servo (lag) -> delta_act (clamp)`. Exact discretization
  `delta_servo += (1-exp(-dt/tau))*(delta_cmd-delta_servo)`. `tau_servo` is a
  `Scenario` field, default **10.6 ms (15 Hz)**; `tau_servo=0` is an exact
  passthrough. All Phase-0.2 scenarios + the envelope BASE are pinned to
  tau=0, so the theta0=10 regression and everything else reproduce 0.2 exactly.
  Anti-windup now keys off servo POSITION at the stop, not cmd!=act (see
  [[servo-lag]] for why). New analysis lives in `sim/servo_lag.py` (imports the
  one `simulate()`; adds nothing to the control law).
- **Why lag erodes damping:** delivered gimbal ~ command shifted back by tau, so
  effective damping gain `Kd_eff = Kd - tau*Kp`. Poison `tau*Kp ~ tau*wn^2`
  (quadratic) beats medicine `Kd ~ wn` (linear) at `wn_crit = 2*zeta/tau ~ 132
  rad/s`. Exact: 3rd-order Routh gives the same `2*zeta*wn > tau*wn^2`.
- **Task 1 (fig `0.3-baseline-lag.png`):** theta0=10, wn=6 — lag nearly invisible.
  Erosion only 4.5%; overshoot +0.454 -> +0.459 deg, settling unchanged. Ki=0 so
  the integrator is idle => the change is pure phase, not windup. As predicted.
- **Task 2 (fig `0.3-wn-sweep.png`):** overshoot/settling vs wn, tau fixed.
  Sim onset of a sustained (clamp-bounded) **limit cycle** at wn ~ 114, just
  under the linear 132. **Deliverable "max loop speed for this actuator":**
  practical ceiling wn <~ 40 rad/s (<30% damping erosion). No-lag stays fast/
  stable at every wn — the death is caused by the lag, not by high gain.
- **Task 3 (fig `0.3-windup-lag.png`):** theta0=30, +0.2 N*m bias. Lag adds only
  **~11 ms** time-at-stop (112 -> 123 ms, conditional AW), overshoot unchanged.
  **Milder than I expected** — at wn=6 the lag/windup coupling is 2nd order.
- **Task 4 (figs `0.3-envelope-lag.png`, `0.3-envelope-fast.png`):** SURPRISE —
  at the design wn=6 the recoverable envelope is **essentially unchanged**
  (2617 -> 2616, one point). Envelope is saturation-limited: bang-bang arcs last
  hundreds of ms, the 10 ms servo is negligible, and wn=6 is 22x below wn_crit.
  Push to the wn=40 ceiling and the lag carves a visible band off the fast
  corners: **2617 -> 2338 (-10.7%)**. So lag's envelope cost is gated by loop
  speed, like everything else in 0.3.
- Run: `python sim/servo_lag.py` (~3 min; four 61x61 envelope sweeps dominate).
  Regression harness still `python sim/pitch_1dof.py`.
- TODO for me: learning-log entry in my own words on WHY the delay reads as
  negative damping (the "brakes applied a beat late push instead" picture),
  before Phase 0.4 (thrust curve).
