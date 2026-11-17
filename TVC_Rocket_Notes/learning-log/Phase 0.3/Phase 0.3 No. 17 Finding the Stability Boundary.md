# Finding the Stability Boundary

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

A trace staying small is not enough to say it is stable. A slow instability might not get large before the run ends. A large trace could also be decaying.

For an oscillatory mode, fit its envelope:

$$a(t)\approx C e^{\sigma t},\qquad \ln a(t)\approx\ln C+\sigma t$$

σ < 0 means decay; σ > 0 means growth. Near zero, fit uncertainty, the numerical floor, and the observation window matter. A failed fit is **unknown**, not automatically stable.

There is a concrete bug to repair before using the older onset analysis: `servo_lag.envelope_growth()` returns negative infinity when the fit fails. That can turn “could not measure” into “decayed.” `_linear_onset()` also starts at 0.1°, which can clip at the gains being tested.

`0.3-onset-window.png` is historical and its old ~128 boundary interpretation is superseded. `0.3-onset-vs-invtaueff.png` is the later sampled-model comparison. For the nominal PD model with τ = 10.6 ms, ζ = 0.7 and a 1 ms controller period, the exact sampled boundary is 116.2915 rad/s.

Fitting alone did not fix the discrepancy. The experiment also needs unclipped data and plant-step convergence against the sampled eigenvalues.

takeaway: separate measurement quality, mathematical model, and numerical accuracy before explaining why a boundary moved.

Connected: [Phase 0.3 No. 14 Small Disturbances vs Large Disturbances](Phase%200.3%20No.%2014%20Small%20Disturbances%20vs%20Large%20Disturbances.md) · [Phase 0.3 No. 25 Why Effective Delay Was Not Enough](Phase%200.3%20No.%2025%20Why%20Effective%20Delay%20Was%20Not%20Enough.md) · [Phase 0.3 No. 26 Numerical Convergence vs Physical Timing](Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md)

## Graph-by-graph analysis

[wn-sweep](../../analysis/phase-0.3-graphs.md#04-wn-sweep), [onset-window](../../analysis/phase-0.3-graphs.md#06-onset-window), [sigma-vs-theta0](../../analysis/phase-0.3-graphs.md#11-sigma-vs-theta0).
