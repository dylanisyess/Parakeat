# Sampling and Candidate Mode Locking

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

A sampled controller only changes its command on control ticks. This can affect the nonlinear orbit, even though the plant keeps moving between ticks.

`0.3-mode-locking.png` explores changing the controller period. The previous review records periods near 0.05108 s versus roughly 0.198–0.294 s at ω_n = 126. That supports timing dependence, not a universal rule that every frequency must sit on a fixed sampling grid.

For a candidate locked orbit, sample the full state at controller ticks and look for recurrence after N ticks. Matching angle alone is not enough: rate and servo position must also return. Then perturb the state and see whether nearby trajectories approach the same orbit if claiming attraction.

There is another distinction: repeating exactly at one plant step is not the same as surviving plant-step refinement. The existing `out/s6_table.md` reports failed step invariance at fixed ω_n = 125. Treat the nonlinear orbit claims as provisional until that sensitivity is resolved.

takeaway: the current nonlinear cases are useful numerical observations. They do not yet establish a hardware limit cycle or a converged classification of all possible orbits.

Connected: [Phase 0.3 No. 12 Limit Cycles](Phase%200.3%20No.%2012%20Limit%20Cycles.md) · [Phase 0.3 No. 15 Growing Oscillations](Phase%200.3%20No.%2015%20Growing%20Oscillations.md) · [Phase 0.3 No. 26 Numerical Convergence vs Physical Timing](Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md)

## Graph-by-graph analysis

[sigma-vs-theta0](../../analysis/phase-0.3-graphs.md#11-sigma-vs-theta0), [lc-traces](../../analysis/phase-0.3-graphs.md#12-lc-traces), [amp-vs-deltamax](../../analysis/phase-0.3-graphs.md#13-amp-vs-deltamax), [mode-locking](../../analysis/phase-0.3-graphs.md#18-mode-locking).
