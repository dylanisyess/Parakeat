# Small Disturbances vs Large Disturbances

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

A small disturbance asks whether the equilibrium is locally stable. A large disturbance also asks what the clamp does after the linear model stops applying.

At zero rate and zero integrator state, the first command is:

$$\delta_{raw}(0)=-K_p\theta_0$$

So “small angle” does not automatically mean “unclipped.” At ω_n = 120 rad/s, θ_0 = 0.1° asks for about 10.45° of gimbal, beyond the 5° limit. That old experiment cannot be called a linear-onset test.

For a valid small-signal measurement, the command must stay inside the clamp throughout the fitted window. If the unstable response eventually clips, stop the linear fit before that happens.

The existing regression cases test decay at ω_n = 110 and growth at 120 for their configured steps and initial conditions. `0.3-sigma-vs-theta0.png` explores how the fitted growth changes with initial angle.

What this does NOT establish: that every initial condition below onset recovers, or that no subcritical branch exists anywhere. A finite sweep cannot classify the whole nonlinear system.

takeaway: local stability and large-disturbance recovery are different questions. Keep the first one unclipped, and use the envelope/finite-amplitude experiments for the second.

Connected: [Phase 0.3 No. 17 Finding the Stability Boundary](Phase%200.3%20No.%2017%20Finding%20the%20Stability%20Boundary.md) · [Phase 0.3 No. 22 What the Recoverable Envelope Means](Phase%200.3%20No.%2022%20What%20the%20Recoverable%20Envelope%20Means.md)

## Graph-by-graph analysis

[onset-window](../../analysis/phase-0.3-graphs.md#06-onset-window), [sigma-vs-theta0](../../analysis/phase-0.3-graphs.md#11-sigma-vs-theta0).
