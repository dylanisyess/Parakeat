> [!note] Phase 0.3 close-out — 2026-11-17
> The hard-coded "measured slope 1.44" title was removed from the figure; that +2.8 % was plant-integrator bias. See [phase-0.3-validation](../../phase-0.3-validation.md).

# Scaling Is Not Independent Validation

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

A graph can agree perfectly with an equation because the graph was generated from that equation.

For continuous-time, unclipped PD with a first-order servo:

$$\omega_{n,crit}=\frac{2\zeta}{\tau}$$

At fixed ζ, plotting this against 1/τ must give a straight line with slope 2ζ. That is a useful illustration, but it is not independent evidence from simulation.

`servo_analysis.plot_wncrit_vs_invtau()` generates `0.3-wncrit-vs-invtau.png` directly from this identity. The title also claims a measured slope of 1.44, but that number is hard-coded rather than fitted from independently measured points in that function.

To validate scaling experimentally, measure onset at several τ values, keep the timing assumptions explicit, refine the plant step, and fit the independent measurements. Compare residuals and uncertainty, not just whether the line looks straight. With a fixed nonzero controller period, the continuous formula is not the exact target anyway.

takeaway: remove the unsupported measured-slope title or supply the actual measurements. An analytic illustration is still useful when it is labelled honestly.

Connected: [Phase 0.3 No. 5 Routh Hurwitz on a Cubic 7.25.26](Phase%200.3%20No.%205%20Routh%20Hurwitz%20on%20a%20Cubic%207.25.26.md) · [Phase 0.3 No. 25 Why Effective Delay Was Not Enough](Phase%200.3%20No.%2025%20Why%20Effective%20Delay%20Was%20Not%20Enough.md) · [Phase 0.3 No. 26 Numerical Convergence vs Physical Timing](Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md)

## Graph-by-graph analysis

[wncrit-vs-invtau](../../analysis/phase-0.3-graphs.md#05-wncrit-vs-invtau), [amp-collapse](../../analysis/phase-0.3-graphs.md#15-amp-collapse), [ridge-and-p3refit](../../analysis/phase-0.3-graphs.md#16-ridge-and-p3refit).
