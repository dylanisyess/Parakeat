# Phase ladder

Current stage: **0.3 validated and closed (2026-11-17); 0.4 not started.** See [the validation record](phase-0.3-validation.md), [graph analyses](analysis/phase-0.3-graphs.md) and [the handoff](build-log/phase-0.3-handoff.md).

## Simulation and control design

| Phase | Status | Adds | Completion evidence |
|---|---|---|---|
| 0.1 | Implemented | Pitch dynamics and PID | Compare ideal responses with analytic predictions |
| 0.2 | Implemented; merged in PR #1 | Gimbal clamp, anti-windup and recovery grid | Baseline regression, bias/windup comparison and defined recovery classifier |
| 0.3 | **Validated, closed 2026-11-17** | Servo lag and sampled-control analysis | Met: measurement defects fixed, fixed-controller convergence to the exact sampled model, core comparisons reproduced with configs/revision, nonlinear orbit claims labelled provisional |
| 0.4 | Planned | Real motor thrust curve | State whether only thrust varies; test changing authority and define behavior near burnout |
| 0.5 | Planned | Sensor noise and bias | Quantify attitude error and gimbal activity under stated sensor assumptions |
| 0.6 | Planned | LQR/LQI comparison | Compare with PID under the same limits, timing, information and disturbances; do not presume one wins |
| 0.7 | Planned | State estimation | Test estimated-state control, including powered-flight acceleration rather than gravity-only accelerometer assumptions |

The order of later modeling phases can be revised with a recorded rationale. Phase 0.3's nonlinear extensions do not require a complete bifurcation classification, provided unresolved results remain labelled provisional.

## Hardware and flight stages

| Stage | Scope | Gate before advancing |
|---|---|---|
| 1 — avionics | Sensors, timing, logging and actuator interfaces | Measured sensor/actuator behavior, timing and attitude estimates compared against references |
| 2 — constrained EDF stand | Attitude control on a pivot | Verify torque signs, load-dependent servo behavior and repeatable disturbance rejection; include pivot gravity/friction |
| 3 — optional EDF hopper | Controlled free flight and landing | Coupled attitude/translation, altitude/velocity control, throttle dynamics, thrust margin and landing logic |
| 4 — rocket ascent | Eventual TVC-stabilized boost | Appropriate hardware identification, uncertainty tests, flight states and recovery/fault handling |

An attitude controller alone does not establish hopping or landing capability. A single gimbaled thrust vector also does not independently command roll torque. Coupled rotation, translation, aerodynamic effects and changing mass/CG/inertia need explicit treatment before free flight.

## Assumptions that later phases must address

- In general, control effectiveness is k(t)=T(t)L(t)/I(t). A thrust-only experiment must say when L and I remain fixed.
- At zero thrust the gimbal produces no thrust-vector torque. Success cannot mean arbitrary attitude holding indefinitely after burnout.
- Accelerometers measure specific force. During powered translation, interpreting them as a gravity direction can corrupt attitude estimates.
- Numerical step refinement, physical loop-rate changes and actuator identification answer different questions.

Propulsive landing remains a stretch goal, not the present project's completion criterion. No stage is marked complete merely because an ideal simulation is stable.
