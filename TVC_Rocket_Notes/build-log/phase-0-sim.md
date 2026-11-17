> [!important] Current status — 2026-11-17
> This is a historical build log. The July onset interpretation (~128 rad/s, all below-boundary ICs decay) and measured-scaling claims below are superseded by [phase-0.3-closeout-review](phase-0.3-closeout-review.md). Current notes and remaining work: [phase-0.3-index](../learning-log/phase-0.3-index.md). Original dated entries remain intact.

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
- Added a servo pole in `simulate()`, default order **clamp_then_lag** (firmware
  limit, then servo): `delta_raw -> delta_clamped (+/-5) -> delta_servo (lag) ->
  delta_act`. Exact ZOH discretization. `tau_servo` default **10.6 ms (15 Hz)**,
  `servo_order` and `dt_ctrl` are new `Scenario` fields. `tau_servo=0` is an exact
  passthrough for BOTH orderings; Phase-0.2 scenarios + envelope BASE pinned to
  tau=0, so 0.2 reproduces exactly. Anti-windup keys off the **firmware clamp**
  (`delta_raw != delta_clamped`), not the servo position (see [servo-lag](../decisions/servo-lag.md)).

### 2026-07-20 (later) — Phase 0.3 REVISED after review
The first pass had real quantitative errors. Corrected, all checked against exact
cubic roots / measured from logs:
- **Item 0 (blocking):** three of the four 0.2 regression asserts were DEAD on the
  committed tree — `plot_saturation()` wrote to a `figures/` folder never tracked
  in git, so on a clean checkout it raised `FileNotFoundError` *before* the asserts
  and "regression OK" never printed. Rerouted plots to `out/` and added
  `sim/test_regression.py` (no plotting, exit code) so a savefig can never shadow a
  check again. All four now green.
- **zeta_eff was wrong.** Naive `zeta - wn*tau/2` (4.5% erosion at wn=6) dropped the
  `tau*Kd*alpha` reduced-inertia term. Correct: `zeta_eff ~ zeta + wn*tau*(zeta^2
  - 1/2)`, crossover at **zeta = 1/sqrt(2)**. Below it lag erodes, above it lag
  **IMPROVES** damping; our zeta=0.7 is the null (true erosion 0.2%, not 4.5%).
  **Headline (fig `0.3-zeta-sweep.png`, measured by Prony fit):** zeta 0.5->0.482,
  0.7->0.699, **0.9->0.925 (better!)**. Matches exact roots to <0.001.
- **Ceiling recomputed from exact roots (fig `0.3-wn-sweep.png`):** the "wn~40" was
  a naive-formula artifact (at wn=40 true zeta_eff=0.407, not 2nd order at all).
  Real ceilings: **wn <~ 18** (servo pole >= 3x pair -> still 2nd order; use this),
  wn <~ 33 (zeta_eff >= 0.5). wn_crit = 132 stands (fig `0.3-wncrit-vs-invtau.png`
  confirms wn_crit vs 1/tau is a line, slope 2*zeta).
- **The "114" onset was NOT subcritical (fig `0.3-onset-window.png`).** Below the
  boundary every IC decays given time; the apparent 10-deg-step onset climbs with
  the window (112 at 10 s -> 129 at 80 s -> wn_crit). It's a finite-window artifact
  of zeta_eff -> 0, plus a small (~4 rad/s) ZOH-delay term that tracks
  `2*zeta/(tau + dt_ctrl/2)`. `dt_plant = dt_ctrl = 1 ms` in 0.2 (now separable).
- **Task 3 windup (clamp_then_lag):** firmware-clamp time RISES with lag
  (111.5 -> 133 ms, conditional AW), time-at-rail DROPS (114 -> 91.5 ms), overshoot
  null. The earlier "+11 ms" used the wrong lag_then_clamp model.
- Run: `python sim/servo_lag.py` (zeta/baseline/wn/onset/windup/envelopes) +
  `python sim/servo_analysis.py` (root analysis). Regression: `python
  sim/test_regression.py`.
- TODO for me: learning-log entry in my own words on the zeta=1/sqrt(2) crossover
  (why a late correction can HELP a heavily-damped loop), before Phase 0.4.

### 2026-11-17 — Phase 0.3 documentation and merge handoff

Added connected learning drafts No. 13–27, corrections to earlier claims, and a source/status register for all 18 figures. Reran the existing regression harness: 26/26 passed. Recomputed the nominal sampled boundary as 116.2915 rad/s and continuous boundary as 132.0755 rad/s. No simulation implementation or gains changed.

The technical closeout remains: repair onset measurement and time/metric semantics, reproduce core results, run fixed-controller convergence, then finalize figures and merge. The detailed authorized handoff is [phase-0.3-claude-prompt](phase-0.3-claude-prompt.md). No merge was performed in this documentation pass.

### 2026-11-17 — GitHub presentation and graph analysis

Completed the individual analysis page for all 18 existing graphs and reran the small documentation snapshot. Replaced the Claude handoff with a current validation checklist and draft PR text. Updated public navigation and README; scientific completion remains pending the documented checks. See [graph analysis](../analysis/phase-0.3-graphs.md) and [validation status](../analysis/phase-0.3-validation.md).
