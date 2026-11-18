This concept describes the idea that the negative damping τKp grows quadratically compared to Kd's damping.

The cubic stability condition was:
Kd > τKp 
[Phase 0.3 No. 5 Routh Hurwitz on a Cubic 7.25.26](Phase%200.3%20No.%205%20Routh%20Hurwitz%20on%20a%20Cubic%207.25.26.md)

**Why Kp grows quadratically**

Without servo lag, desired second order characteristic equation is:
s^2+2ζωₙs+ωₙ^2=0

Rocket controller equation is:
s^2 + kKds + kKp  = 0

match coefficients:
Kd = 2ζωₙ/k
Kp = ωₙ^2/k

This shows that 
Kd ∝ ωₙ (grows linearly)
Kp ∝ ωₙ^2 (grows quadratically)

Margin = ωₙ(2ζ-τωₙ)/k
ωₙ critical when = 2ζ/τ

Increasing kP is required when you want to increase ωₙ (correction speed), but the delayed action of that gain creates anti damping. We cannot tune PD gains to escape this, some other  ways are structural (smaller τ, reduce requested closed loop bandwith, etc)

Define ε = ωₙ * τ
This compares loop timescale to servo's
T_loop = 1/ωₙ
T_servo = τ
ε = T_servo/T_loop
ε<1: servo is faster than desired attitude response
ε = 1: servo and attitude dynamics have comparable speeds
large ε = requested attitude loop is too fast relative to the servo

stability condition becomes ε < 2ζ

τ and ω_n never appear separately anywhere in this phase. They only ever appear as their product. This has two payoffs:

1. **ζ_eff ≈ ζ + ε(ζ² − ½)** from Concept 2 is now readable as a function of ε and ζ, which is why one crossover value 0.707 applies universally.
2.  ε can be increased by increasing ωₙ or τ. The critical condition is ωₙ = 2ζ * (1/τ). We can plot ωₙ against 1/τ to fine a line through the origin with slope 2ζ. If the simulation does not follow that, something in the sim depends on τ and ω_n separately, which the physics says is impossible.

Controller zero and servo pole interpretation: 
ω_z (frequency of controller's zero) = K_p/K_d = ω_n/(2ζ) 
ω_p (frequency of servo's pole) = 1/τ 
The condition ω_n < 2ζ/τ is identical to ω_z < ω_p

Basically, the PD controller's zero must occur at a lower frequency than the servo's pole

Phase budget: A double integrator supplies −180° on its own; it's marginally stable by construction. The PD zero buys back +arctan(2ζ) = +54.5° of lead, and that lead is the only thing keeping the loop stable. The servo then removes arctan(ω_nτ) = -54.5. When ω_n = 2ζ/τ the two are exactly equal and the lead is fully cancelled, leaving a bare double integrator: oscillation with no brake. So servo lag doesn't attack the rocket, it attacks your D term.

Four independent routes give the same threshold: phasor balance (No. 1), Taylor expansion (No. 2), Routh–Hurwitz (No. 5), and phase bookkeeping (here). Convergence from four directions means the result is structural, not an artifact of one method.
