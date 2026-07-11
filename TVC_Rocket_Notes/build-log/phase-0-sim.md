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

### (date)
-
