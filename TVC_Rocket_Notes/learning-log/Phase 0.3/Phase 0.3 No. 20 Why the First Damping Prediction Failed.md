# Why the First Damping Prediction Failed

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

The first explanation only kept the delayed-P negative damping. That left out part of the delayed-D behavior.

For slow commands relative to the servo:

$$\delta_{act}\approx-K_p\theta-(K_d-\tau K_p)\dot\theta+\tau K_d\ddot\theta$$

Substituting into θ̈ = kδ_act and moving acceleration terms left gives:

$$ (1-\tau kK_d)\ddot\theta+k(K_d-\tau K_p)\dot\theta+kK_p\theta=0$$

The coefficient of θ̈ acts like reduced effective inertia. The rocket's actual inertia has not changed. This is a low-frequency approximation to the combined dynamics.

Keeping both effects gives:

$$\zeta_{eff}\approx\zeta+\omega_n\tau(\zeta^2-1/2)$$

The first-order correction changes sign at ζ = 1/√2. Our ζ = 0.7 is close, which helps explain why the baseline barely changes. It is not exactly zero effect, and the crossover is a first-order result rather than a universal boundary at every speed.

Read `0.3-baseline-lag.png`, `0.3-zeta-sweep.png`, and `0.3-zeta-eff-formulas.png` together. The first shows the small baseline difference; the second varies damping; the third shows where the approximation fails against the continuous cubic roots.

takeaway: “lag improves modal damping in this regime” does not mean adding delay improves the whole controller. Extra modes, sampling, and actuator demand still matter.

Connected: [Phase 0.3 No. 2 Effective Inertia Change 7.22.2026](Phase%200.3%20No.%202%20Effective%20Inertia%20Change%207.22.2026.md) · [Phase 0.3 No. 18 Comparing Lag and No Lag](Phase%200.3%20No.%2018%20Comparing%20Lag%20and%20No%20Lag.md) · [Phase 0.3 No. 27 Connecting Servo Lag Back to Gains](Phase%200.3%20No.%2027%20Connecting%20Servo%20Lag%20Back%20to%20Gains.md)

## Graph-by-graph analysis

[baseline-lag](../../analysis/phase-0.3-graphs.md#01-baseline-lag), [zeta-sweep](../../analysis/phase-0.3-graphs.md#02-zeta-sweep), [zeta-eff-formulas](../../analysis/phase-0.3-graphs.md#03-zeta-eff-formulas).
