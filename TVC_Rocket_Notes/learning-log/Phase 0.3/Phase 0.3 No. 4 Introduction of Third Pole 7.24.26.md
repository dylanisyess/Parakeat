

a system's order is exactly equal to the total number of state variables required to describe it. Each state variable represents a single "memory" or energy storage element in the system.

Current states:

| Variable | What           | Why it needs memory          |
| -------- | -------------- | ---------------------------- |
| θ        | Orientation    | Integral of rate             |
| θ'       | Rate           | Integral of torque           |
| δ_act    | Servo Position | Integral of servo' own error |

The third was introduced in Phase 0.3 -> biggest structural change in 0.3.

PD control does not add a state because it only uses θ and θ'. PD control is algebraic. However, the I term would add a state as it is the integral of entire past error

τθ''' + θ '' + kKdθ' + kKpθ  = 0
This differential equation represents the closed-loop pitch dynamics of a Thrust Vector Control (TVC) rocket where servo lag has been introduced.

the τθ''' represents the servo lag. (highest degree * smallest parameter). When τ = 0 (no servo lag), the τθ''' term disappears and the polynomial's degree falls from three to two.

Setting τ = 0 also means
 τ * δ_act' + δ_act = δ_cmd 
δ_act  = δ_cmd 

The pole disappears because:

Consider the servo by itself:
 τ * δ' + δ
 the pole is: s = -1/ τ 
 lim τ->0 -1/τ = -infinity (approaches)

What this actually means is that since the pole approaches negative infinity, the servo's motion is infinitely fast and disappears from the slower rocket response.

This shows how this equation is a singular perturbation. When a small parameter approaches zero in a regular perturbation, the solution behaves smoothly, but in a singular perturbation, the solution changes rapidly in narrow boundary layers and is categorized when a small change changes the order of the equation

It is important to know that this equation is a singular perturbation because
- The "disappearing" pole goes to infinity, meaning it goes really far left in the s plane and decays incredibly fast
- We cannot simply set τ = 0, even though it's small. The τ = 0 model predicts the loop is stable at every ω_n, which is false, it has deleted the very mode responsible for instability. The lag doesn't add a bad pole (the servo pole stays real and negative, ending up back at −1/τ at criticality). What it does is make the third-order Routh condition apply, allowing the complex pair the vehicle's own attitude mode to migrate right and cross into the RHP at ω_n = 2ζ/τ, oscillating at ω_n,crit ≈ 132 rad/s ≈ 21 Hz. That's ~20× faster than the design loop, so it appears as fast oscillation on top of the slow attitude response.
- It warns us about boundary layers, where at first, the θ''' term will be really big at launch when the servo is moving a lot, and then the θ''' will decrease and drop close to zero. We need to ensure the fast mechanical twitching of the servo doesn't destabilize the slower, heavier orientation of the whole rocket.