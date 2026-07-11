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
