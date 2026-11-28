> Current connected learning notes: [phase-0.3-index](phase-0.3-index.md). New No. 13–27 entries are AI-assisted drafts for read-through and explain-back, not checked-off understanding.

# Control Theory — Learning Log

The point of this note: as AI writes the control/estimation/dynamics code, I write down what I actually learned here — in my own words. If I can't explain it here, I don't understand it yet.

Format suggestion per entry: **what it is / why it's used / what confused me / what clicked.**

---

## Concepts to work through (roughly in order)
- [ ] Rigid-body rotational dynamics — how a torque changes angular velocity and angle
- [ ] Thrust-vector control — how gimbaling the nozzle produces a torque
- [ ] PID control — the intuition-builder for holding an angle
- [ ] State estimation — complementary filter, then Kalman filter (fusing gyro + accel)
- [ ] LQR / LQI — how to compare it fairly against PID for attitude tracking here
- [ ] Underactuation & non-minimum-phase behavior — why this plant is genuinely tricky
- [ ] The shifting plant — mass/CG/thrust change as the motor burns (later: gain scheduling / adaptive)

---

## Entries

Each entry is its own note, written in the format above.

### Phase 0.2
- [Phase 0.2 No. 1 PID controller 2026.7.12](Phase%200.2/Phase%200.2%20No.%201%20PID%20controller%202026.7.12.md)
- [Phase 0.2 No. 2 Understanding correction speed - Phase 0.2 2026.7.12](Phase%200.2/Phase%200.2%20No.%202%20Understanding%20correction%20speed%20-%20Phase%200.2%202026.7.12.md)
- [Phase 0.2 No. 3 failures accounted for 2026.7.12](Phase%200.2/Phase%200.2%20No.%203%20failures%20accounted%20for%202026.7.12.md)
- [Phase 0.2 No. 4 Windup graphs 2026.7.12](Phase%200.2/Phase%200.2%20No.%204%20Windup%20graphs%202026.7.12.md)
- [Phase 0.2 No. 5 Recoverable Envelope Graph 2026.7.19](Phase%200.2/Phase%200.2%20No.%205%20Recoverable%20Envelope%20Graph%202026.7.19.md)
- [Phase 0.2 No. 6 PR Writeup 2026.7.19](Phase%200.2/Phase%200.2%20No.%206%20PR%20Writeup%202026.7.19.md)

### Phase 0.3
See [phase-0.3-index](phase-0.3-index.md) for the full reading order.
