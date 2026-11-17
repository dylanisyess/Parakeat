# Connecting Servo Lag Back to Gains

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

The point of all this analysis is to decide what gains make sense, not just collect interesting oscillations.

The existing baseline uses m = 0.8 kg, length = 0.7 m, I = m·length²/12, L = 0.3 m and constant T = 15 N. That gives k = TL/I ≈ 137.755 s⁻². With design ω_n = 6 rad/s and ζ = 0.7:

$$K_p=\omega_n^2/k\approx0.26133,\qquad K_d=2\zeta\omega_n/k\approx0.06098\ \mathrm{s}$$

These are gain labels derived from the ideal two-state model. With the servo added, the continuous PD poles are approximately −85.54 and −4.400 ± 4.510j s⁻¹. The actual modes need to be checked rather than assuming the design labels remain exact.

The ~18 rad/s figure is where the chosen continuous-model separation criterion (servo pole at least 3× the pair magnitude) begins to fail. It is not a universal maximum speed or a recommended flight gain. The 116.29 sampled instability boundary is also not a sensible operating target.

**Working recommendation:** keep the existing ω_n = 6, ζ = 0.7 baseline for the next comparison, subject to the focused convergence checks. This is a recommendation to review, not a new hardware qualification or a completed gain change.

PID needs its own check. With Ki = 0.3, the extra integrator gives:

$$\tau s^4+s^3+kK_ds^2+kK_ps+kK_i=0$$

For positive gains, continuous stability also requires Ki < kKp(Kd − τKp). The nominal roots are about −85.533, −1.674 and −3.567 ± 3.810j s⁻¹. They are stable in this continuous linear model; sampled timing, clipping, and anti-windup still need separate validation.

Before marking 0.3 done: preserve 0.2 regressions; verify a matched baseline; document the two stability models; converge the relevant runs; reproduce the envelope and windup metrics; state which nonlinear findings remain unresolved.

For 0.4, thrust changes k(t). If only T(t) changes, say that mass, CG and inertia are still fixed. At zero thrust the gimbal has no torque authority, so the success criterion cannot be “hold any attitude forever after burnout.”

**Explain-back before building further:** Why does the PID envelope need more than the PD cubic? Which clock changes when the plant step is refined? Why is 116.29 not the gain recommendation?

Connected: [Phase 0.3 No. 5 Routh Hurwitz on a Cubic 7.25.26](Phase%200.3%20No.%205%20Routh%20Hurwitz%20on%20a%20Cubic%207.25.26.md) · [Phase 0.3 No. 20 Why the First Damping Prediction Failed](Phase%200.3%20No.%2020%20Why%20the%20First%20Damping%20Prediction%20Failed.md) · [Phase 0.3 No. 22 What the Recoverable Envelope Means](Phase%200.3%20No.%2022%20What%20the%20Recoverable%20Envelope%20Means.md) · [Phase 0.3 No. 25 Why Effective Delay Was Not Enough](Phase%200.3%20No.%2025%20Why%20Effective%20Delay%20Was%20Not%20Enough.md) · [Phase 0.3 No. 26 Numerical Convergence vs Physical Timing](Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md)

## Graph-by-graph analysis

[zeta-eff-formulas](../../analysis/phase-0.3-graphs.md#03-zeta-eff-formulas), [wn-sweep](../../analysis/phase-0.3-graphs.md#04-wn-sweep), [windup-lag](../../analysis/phase-0.3-graphs.md#08-windup-lag), [envelope-fast](../../analysis/phase-0.3-graphs.md#10-envelope-fast).
