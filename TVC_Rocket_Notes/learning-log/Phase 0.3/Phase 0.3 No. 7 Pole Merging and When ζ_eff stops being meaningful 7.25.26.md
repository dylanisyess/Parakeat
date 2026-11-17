> [!important] Review correction — 2026-11-17
> The 1/(3τ) result bounds slowest asymptotic modal decay for the stated continuous PD cubic, not settling time or every possible controller. A complex pair can still have a defined modal damping ratio even when it is a poor summary of the whole third-order response. See [phase-0.3-index](../phase-0.3-index.md) for the connected current drafts. Original text is retained below as learning history.

ωₙ_eff = Effective Natural Frequency
ζ_eff = effective damping ratio

Once the servo pole becomes comparable to the attitude poles, you should stop judging the complete controller with only ζ and ωₙ. Inspect all three poles and report the actual decay rate, ringing frequency, and pole separation.

An ideal second order attitude model has two poles, usually a complex pair:

s = a +- jb

The pair complete defines the system's natural response. Therefore, these two numbers are sufficient:

ωₙ_eff = sqrt(a^2 + b^2)
ζ_eff = -a/sqrt(a^2 +b^2)

But once you have the servo, you have a third pole: r, where r is normally a negative real pole

Decay rate α = |a|
Settling time = 4/|a|
Ringing frequency = b

decay metric: α_dominant (dominant decay rate) = -max<sub>i</sub> Re(s<sub>i</sub> )
Meaning: find the stable pole whose real part is closest to zero.

**Pole separation**

Real servo related mode decays much faster than attitude pair. Once it becomes negligible, the remaining response resembles a second order system. If there is strong separation, a second order approximation can likely be reasonable

Test: R = |Re($S_{\text{fast}}$ )|/|Re($S_{\text{dominant}}$ )
Second order approximation is likely reasonable if R > 5 (Some places say anywhere from 2-10, but we will use 5).
We will use second order approximation when R > 5, which is when ωₙ < 15

the quoted separation definition can become misleading near the imaginary axis. At the stability boundary (a=0), its ratio becomes infinite because it divides by zero, even though the system is marginally stable. Therefore, never use separation without also checking for dominant decay rate and complex pole frequency.

*Historical attachment `Pasted image 20260725170819.png` is not present in this repository. The original reference is retained here; use the linked text derivations and [current graph analysis](../../analysis/phase-0.3-graphs.md) for the available evidence.*

Notice that decay peaks at ωₙ = 33. After that, asking for a faster nominal loop no longer produces faster settling. Raising ωₙ makes the loop slower to settle and less damped, meaning both values get worse together.

So:
Conservative (design): ω_n ≲ 15, where pole separation ≥ 5× and the second-order description you designed with is still true.  
Absolute (physics): ω_n ≈ 33, beyond which measured settling time gets worse.

**Vieta checks** 

They are a quick way of checking if the calculated roots of a polynomial equation are correct using Vieta's formulas.

For τs^3 + s^2 + 2ζωₙs + ωₙ ^2 ,
s1 + s2 + s3 = -1/τ
s1 * s2 * s3 = -ωn^2 / τ

**Hard decay rate bound**

Since the sum of all three poles is fixed, if you try to push two poles far left, the third cannot independently remain far left because their sum must stay fixed.

The best possible sharing occurs when all real parts of the three poles meet at s = -1/3τ
therefore, the larges possible asymptotic decay rate for this specific cubic structure is α_max = 1/3τ

No controller can settle the loop faster than 1/3τ. The only thing that would change it is a faster servo

See [Phase 0.3 No. 7b Servo Limited Decay-Rate Bound 7.25.26](Phase%200.3%20No.%207b%20Servo%20Limited%20Decay-Rate%20Bound%207.25.26.md) for more info

**Takeaway for how to use it in the controller:**

For every proposed gain set and representative flight condition:
0. verify vieta before trusting any roots
1. Construct the exact characteristic polynomial:
τs^3 + s^2 + kKds + kKp 
2. Calculate all three roots.
3. Reject the design if max<sub>i</sub> Re(s<sub>i</sub> ) >= 0
4. Calculate the dominant decay rate: α = -max<sub>i</sub> Re(s<sub>i</sub> )
5. Estimate settling time (4/α) and verify it in simulation.
6. If there is a complex pair, report its ringing frequency and pair damping ratio.
7. Check whether the actuator-related pole is genuinely faster. If separation is weak, do not use second-order formulas as your primary evidence.
8. Repeat across uncertainty in:
- Servo time constant
- Thrust and mass properties
- Moment of inertia
- Sensor/filter delays
- Control-loop timing
- Aerodynamic effects
9 . Finally verify nonlinear effects such as servo rate limits, position saturation and deadband. Pole analysis only describes the unsaturated linear model.
