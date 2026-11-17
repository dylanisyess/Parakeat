Damping is when an oscillating system loses energy (typically what the D term in a PID controller does.)
Stiffness is how strongly a system reacts when displaced from its equilibrium (in this case, how strongly/quickly the rocket tends to swing back toward its desired orientation.)

For the rocket, it is oscillating back and forth. Every time it is off center our PID controller tells the gimbal to adjust for it. However, that gimbal servo has a delay. This means that for every adjustment it will initially push the rocket back towards zero, but when it is at zero the gimbal will still be holding the original command, causing overshoot and acceleration past 0, causing negative damping.

For an oscillation at frequency ω, the servo's delay τ corresponds to a phase difference φ = arctan(ωτ). (We can express the delay as phase difference (φ, in degrees)). 

We can see this mathematically in this equation:
*Historical attachment `Pasted image 20260720171725.png` is not present in this repository. The original reference is retained here; use the linked text derivations and [current graph analysis](../../analysis/phase-0.3-graphs.md) for the available evidence.*

A damping torque is any torque proportional to θ̇ with a negative coefficient (−c·θ̇). We can see that the first term is a restoring spring while the second term is positive, torque along velocity, opposite of normal damping. Notice how if something is 90 degrees behind, the system stops acting like a spring as the stiffness (first) term would have cos 90 = 0. The anti damping (second) term has sin 90 = 1, where anti damping is at its fullest.

Caveats: 
- arctan(ωτ) → 90° only asymptotically, so a first-order servo never quite gets there. That's why the threshold is finite rather than the situation being hopeless.
- Amplitude attenuation M = 1/√(1+(ωτ)²) multiplies both terms. Near 90° the servo has essentially stopped moving, so the anti-damping is at full fraction but tiny magnitude. The real danger zone is the middle band — enough lateness to hurt, enough authority to act on it.

We can see a similar story in the derivative term
*Historical attachment `Pasted image 20260720172237.png` is not present in this repository. The original reference is retained here; use the linked text derivations and [current graph analysis](../../analysis/phase-0.3-graphs.md) for the available evidence.*

Here, we can see that the damping has shrunk (first term) and is extra stiff (second term)

Basically, servo lag means that the P value creates negative damping and the D value damping is weakened. Stiffness and damping should be independent, but because of servo delay, the D term can cause stiffness and P term can cause damping.
If the negative damping created by the proportional gain exceeds the remaining derivative damping, each wobble gains energy instead of losing it.
