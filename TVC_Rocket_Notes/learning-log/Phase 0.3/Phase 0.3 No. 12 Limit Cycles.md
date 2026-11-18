> [!important] Review correction — 2026-11-17
> The amplitude-cancellation argument and blanket “detuning cannot save it” takeaway below are superseded. Keep clamp-input amplitude separate from attitude amplitude. Harmonic balance retains magnitude dependence; higher harmonics exist; sampling does not force every frequency onto a fixed grid. Existing nonlinear orbit evidence remains plant-step-sensitive. See [phase-0.3-index](../phase-0.3-index.md) for the connected current drafts. Original text is retained below as learning history.
>
> **PROVISIONAL (Phase 0.3 close-out):** every limit-cycle, distinct-orbit and mode-locking finding is provisional. The reasons and what would promote them are in [decisions/limit-cycles](../../decisions/limit-cycles.md).


Definition of a limit cycle: A limit cycle is a closed, isolated loop on a system's phase portrait where nearby paths spiral toward or away from the loop over time. It shows that a nonlinear system has a steady, self-sustaining rhythm

α_max is the maximum angular acceleration available at δ_max under the small-angle normalization.

vocab learned:
- LTI system: Linear time-invariant system. Linear: superposition and homogeneity. Time-invariant: the system's own parameters don't change as time passes. Rocket fails both bc saturation means no linearity, burning motor (shifting mass, CG, thrust) means no time-invariance.
- Eigenvalue pair = the numbers that describe how a system's natural motion behave. Each contributes a term e^(λt); for a complex pair a ± jb, the sign of a decides growth or decay and b sets the oscillation frequency. Purely imaginary (a = 0) means it rings forever at constant amplitude.
- homogeneity describes a scaling or balance property. A function is homogeneous if scaling all its inputs by a constant factor t scales the entire output by t^n, where n is the degree of homogeneity. If n =1, output scales w input
- A linear system follows the principle of superposition and homogeneity, meaning the output scales directly and adds predictably with the input. A nonlinear system violates these rules, producing complex, unexpected behaviors like chaos, frequency shifting, or multiple states where output is not proportional to input
- The principle of superposition states that for all linear systems, the net response caused by two or more stimuli is the sum of the responses that would have been caused by each stimulus individually

A linear system cannot have a limit cycle because of the following. Homogeneity for a linear system means that its output will scale exactly the same as input. Its oscillation's amplitude is determined by the input. Limit cycles are isolated. Having homogeneity means that a linear system behaves the same at any amplitude. Nonlinear systems can have a limit cycle because it can behave differently at different amplitudes and therefore select one. A linear system can oscillate forever if it has a purely imaginary eigenvalue pair. However, since it still scales the same, its not a limit cycle as it is not isolated (its a center instead). 

Usually, during saturation, clipping looks like the loop's gain got reduced, and reduced gain is stabilizing. The oscillation grows until the effective gain drops to the critical value and parks there. This doesn't work for the rocket because in deep saturation the gimbal is pinned at δ_max, so the delivered torque doesn't depend on the gain at all. Because the actuator's behavior is identical at every amplitude, growth doesn't move the loop toward stability, so, the gain-reduction story can't be what stops it. Termination has to come from somewhere else. It is instead decided by a bounded torque kinematic mechanism.

**bounded torque kinematic mechanism**

attitude is oscillating at:
θ(t) = A·sin(ωt) 
Aωcos(ωt) //differentiated once
-Aω^2sin(ωt) //differentiated twice (acceleration)

this means that the maximum acceleration during the oscillation is A * ω^2

what the rocket can supply at frequency ω:

- The gimbal can't exceed δ_max, and torque goes as sin(δ), so the ceiling carries a sin(δ_max)/δ_max factor relative to the small-angle normalization.
- In saturation the command is basically a square wave, and only its fundamental drives the oscillation — hence 4/π, the first Fourier coefficient.
- The servo is first-order with time constant τ, so a command at frequency ω arrives attenuated by 1/√(1+(ωτ)²).

Set required equal to available and you get your relation:

A·ω²·√(1+(ωτ)²)/α_max = (4/π)·sin(δ_max)/δ_max

notice that servo attenuation is on required side bc to land a given torque at the airframe, the servo must be commanded larger than that by 1/√(1+(ωτ)²), because the servo attenuates at frequency ω. Omitting it assumes the servo is perfect at the oscillation frequency. At the operating point ωτ isn't small, so this isn't a rounding error.
We want to select amplitude to be what makes the acceleration budget balance.

**Describing function harmonic balance equation**: 1 + N(A)G(jω) = 0

The equation usually allows us to find A and ω together, however, N depends on A only as 1/A. But N always appears in harmonic balance multiplied by the signal amplitude A. The product N·A = (4/π)·δ_max is constant, so A cancels out of the equation entirely. The balance equation that was supposed to determine A no longer contains A.

*This only holds in deep saturation. Near onset, N(A) transitions smoothly down from 1, so A doesn't cleanly cancel and the normal coupled harmonic balance still applies. The triangular structure below is a deep-saturation result.*

Instead of calculating both at once, we need to calculate frequency first.
ω is set by the phase condition of the linear loop, where accumulated lag from the servo (τ) and the sampling/hold (Δt) reaches the critical phase.  Because the loop is sampled, ω doesn't vary continuously: it locks to the sampling grid.
we feed ω into the equation and find A

For our tests, amplitude looked like it was trending with saturation depth, but it was actually moving through ω, since ω sits inside the amplitude equation twice (once as ω² and once inside the servo attenuation.)

takeaway: if rocket is saturated and diverging, turning gains down will not save you. The instinct for an oscillating loop is to detune it, and in the saturated regime that instinct is wrong
