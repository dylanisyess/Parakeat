# Symbol Reference — TVC Pitch Control

## State (what the rocket is doing)
| Symbol | Say it as           | Meaning                                             | Units            |
| ------ | ------------------- | --------------------------------------------------- | ---------------- |
| θ      | "tilt"              | Pitch angle — how far the body leans from vertical  | rad (plots: deg) |
| θ̇ = ω | "tilt rate"         | How fast the tilt is changing (gyro measures this)  | rad/s            |
| θ̈     | "tilt acceleration" | How fast the rate is changing — what torque creates | rad/s²           |

## Plant (the physical rocket)
| Symbol   | Say it as      | Meaning                                                                                     | My value        |
| -------- | -------------- | ------------------------------------------------------------------------------------------- | --------------- |
| T        | "push"         | Motor thrust. Constant for now; becomes T(t) in 0.4                                         | 15 N            |
| L        | "lever"        | Distance from CG down to the nozzle pivot                                                   | 0.3 m           |
| I        | "stubbornness" | Moment of inertia — resistance to being spun                                                | 0.033 kg·m²     |
| k = TL/I | "authority"    | rad/s² of tilt-acceleration per rad of gimbal. THE number. Secretly k(t) once thrust varies | 137.8           |
| δ        | "nozzle angle" | Gimbal deflection — the ONE thing software controls                                         | rad (±5° limit) |
| δ_cmd    | —              | What the controller *asked for*                                                             |                 |
| δ_act    | —              | What the hardware *delivered* = clip(δ_cmd, ±5°)                                            |                 |

## Controller (the software spring)
| Symbol | Say it as           | Meaning                                                                               | My value |
| ------ | ------------------- | ------------------------------------------------------------------------------------- | -------- |
| e      | "error"             | θ_cmd − θ. What the controller reacts to                                              |          |
| Kp     | —                   | Gimbal per unit of error ("spring stiffness"). DERIVED: ωₙ²/k                         | 0.26     |
| Kd     | —                   | Gimbal per unit of error-rate ("friction"). DERIVED: 2ζωₙ/k                           | 0.061    |
| Ki     | —                   | Gimbal per unit of accumulated error (bias-canceler)                                  | 0.3      |
| ∫e dt  | "the bucket"        | Integrator state. Fills when e>0, drains when e<0, rests at the bias-canceling value  |          |
| τ      | servo time constant | τ>0 means servo has lag, τ=0 means servo is considered instantaneous and has no delay |          |

## Design knobs (chosen at the desk, in this order)
| Symbol         | Say it as        | Meaning                                                                                                      | My value  |
| -------------- | ---------------- | ------------------------------------------------------------------------------------------------------------ | --------- |
| ωₙ             | correction speed | Correction speed — rad of oscillation-cycle per sec. Floor: burn time. Ceiling: gimbal budget (demand ∝ ωₙ²) | 6 rad/s   |
| ζ              | Damping ratio    | Shape of recovery. Low = ringing; 1 = no overshoot; 0.7 = one ~5% overshoot                                  | 0.7       |
| ωd = ωₙ√(1−ζ²) | "damped tempo"   | Actual wobble rate WITH damping — slower than ωₙ. Peak-counting reads ωₙ only on the P-only curve            | 4.3 rad/s |

## Simulation
| Symbol | Meaning | My value |
|---|---|---|
| dt | Timestep / future loop rate | 0.001 s |
| θ₀, ω₀ | Initial tilt / tilt-rate (the disturbance) | scenario-dependent |
| bias torque | Constant unwanted twist (crooked mount). The reason Ki exists | 0.2 N·m test value |

## Derived facts worth memorizing
- Settling time ≈ 4/(ζωₙ) ≈ 0.95 s
- Overshoot = exp(−πζ/√(1−ζ²)) → ~4.6% at ζ = 0.7 (verified in sim: 0.45° on 10°)
- Max authority: θ̈_max = k·δ_max ≈ 12 rad/s² — sets the recoverable envelope
- Gimbal demand scales as ωₙ² — the budget