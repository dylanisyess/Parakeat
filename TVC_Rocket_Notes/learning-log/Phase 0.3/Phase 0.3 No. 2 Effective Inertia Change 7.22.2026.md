
once a delayed servo is driven by a PD controller, its motion contains a small component proportional to the rocket’s angular acceleration. When that term is moved into the rocket’s equation of motion, it looks mathematically like a change in inertia.

Note: This is a low frequency approximation, not a literal reduction in the rocket's physical moment of inertia

**servo equation:**

τ * δ_act' + δ_act = δ_cmd
δ_act = δ_cmd - τ * δ_act'
fast servo w/ small lag -> approx. δ_act' = δ_cmd'
δ_act = δ_cmd - τ * δ_cmd'

The servo approximately produces the current command minus a correction based on how quickly that command is changing. Basically, if the command is changing rapidly, the difference between commanded and actual position is larger.

**PD command**:

δ_cmd = -Kpθ - kdθ'
differentiate to substitute -> δ_cmd' = -Kpθ' - Kdθ''
Substitute into servo approximation: δ_act = (-Kpθ - kdθ') - τ * (-Kpθ' - Kdθ'')
δ_act = -Kpθ - (Kd - τKp)θ' + τKdθ''

- Kpθ described restoring stiffness
-  (Kd - τKp)θ' describes damping reduced by servo lag
-  τKdθ'': new acceleration dependent term

**Compare to standard damped oscillator**

simplified rocket model: θ'' = k * δ_act
substitute approximate actuator output: θ'' = k * (-Kpθ - (Kd - τKp)θ' + τKdθ'')
move acceleration term to left: (1-τkKd)θ'' + k(Kd -τKp)θ' + kKpθ = 0
second-order ordinary differential equation for a damped harmonic oscillator: mx'' + cx' +Kx = 0
m = effective inertia, notice how our equation has the -τkKd that stems from the delayed servo, making it so that the rocket effectively has less inertia.

Reduction of effective inertia ->ω_n increased = 5% increase in natural frequency (6 -> 6.30 rad/s)
Reduction of effective inertia also -> damping is stronger -> partially cancel lost damping from servo lag.

near ζ = 0.707, first order effects on calculated damping ratio cancels. the ζ² − ½ term crosses zero at 0.707, because the effective-inertia effect cancels the anti-damping effect"

A common mistake is designing above ζ = 0.707 to improve damping. However, this is only a first order result. In reality, it results in many other problems such as added third pole and phase lag, reduced stability, larger demand on actuator motion, amplifies sensor noise, physical servo constraints. Raising ζ raises K_d proportionally, and K_d multiplies θ̇ directly into δ_cmd.

