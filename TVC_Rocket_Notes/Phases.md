| Phase          | Adds                                      | Why it matters                                                                                                                                                         | Done when                                                                       |
| -------------- | ----------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------- |
| **0.1** ✅      | 1-DOF pitch dynamics + PID                | The perfect world: plant is θ̈ = k·δ, gains from pole placement (ωₙ, ζ)                                                                                                | Sim matches analytic predictions (overshoot 0.45° ≈ theory's 0.46°)             |
| **0.2** ✅      | ±5° gimbal clamp + anti-windup + envelope | First imperfection: _actuator says no_. Two failure modes: clipping voids the spliced-equation predictions; windup = bucket debt, scales with time-saturated           | Merged as PR #1: windup +18.9°→+2.1°, envelope boundary matches bang-bang limit |
| **0.3** ⟵ next | First-order servo lag (τ ≈ 10.6 ms)       | _Actuator says yes, late._ Lateness eats damping (ζ erodes); past a ωₙ threshold the loop self-oscillates — first failure possible in the fully linear regime          | Measured max-ωₙ threshold; envelope re-run priced in lost area                  |
| **0.4**        | Real motor thrust curve T(t)              | The plant changes mid-flight: k becomes k(t), gains tuned at full thrust go soft as thrust decays → longer saturations, weaker authority at exactly the wrong time     | Controller survives a real F15 curve, including near-burnout behavior           |
| **0.5**        | IMU sensor noise                          | The controller has been reading truth; real gyros/accels deliver noise + drift. D-term on noisy signals is where naive loops fall apart                                | Controller tolerates realistic noise levels without chattering the servo        |
| **0.6**        | LQR / LQI                                 | Pole placement made systematic: define a cost (error vs gimbal effort), math returns optimal gains. The literature says LQI beats PID here — verify it on _your_ plant | Quantified PID-vs-LQR/LQI comparison — your first benchmark-style result        |
| **0.7**        | State estimation (complementary → Kalman) | Controller runs on an _estimate_, not truth: fuse gyro (fast, drifts) + accel (noisy, absolute). Most real flight failures live in the estimate-truth gap              | Estimator tracks truth through noise; closed loop works on estimated state      |

_(0.4–0.7 order is negotiable — noise before LQR is also defensible. This is the sequence from your README roadmap.)_

### Phase 1 — Avionics & sensing _(first hardware)_

Build/buy the flight computer: MCU (Teensy/STM32/ESP32), 9-DOF IMU, barometer, SD logging, LiPo, two high-speed metal-gear servos. Port the estimator from 0.7 onto it. **The sim's dt becomes a real loop rate with real jitter.** Done when: you rotate the board by hand and the attitude estimate tracks truth with low drift. This is where "own the software" pays off versus buying a BPS unit.

### Phase 2 — EDF thrust-vectoring test stand

The gimbal + electric ducted fan (throttleable, restartable, no explosives) mounted on a 1-DOF pivot, then 2-DOF. This is the **iteration-heavy, break-nothing phase** — the sim-validated controller meets reality: real servo lag, real mount flex, real sign conventions (_the_ place you physically verify the δ-polarity that's been a definition until now). Done when: the stack holds attitude and recovers when you poke it.

### Phase 3 — EDF hopper _(optional, highest-value milestone)_

Untethered EDF-powered hop: self-stabilizes, lands upright. Closed-loop free flight with zero pyrotechnics — proves the exact capability the rocket needs, reusably. Your plan calls it the single best de-risking step, and rung 3 alone is already a showable project.

### Phase 4 — Solid-motor flights _(the headline)_

Long-burn flat-curve motors (Estes F15/E9, Aerotech G8/G11), finless so TVC does the stabilizing, parachute recovery because **after burnout you control nothing**. Budget for failures. Done when: one TVC-stabilized ascent. **Stretch — propulsive landing:** genuine moonshot with solids (no throttle); attitude-controlled ascent is the realistic win.