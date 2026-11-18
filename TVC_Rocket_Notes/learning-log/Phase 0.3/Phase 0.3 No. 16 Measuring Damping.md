# Measuring Damping

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

Damping is about how quickly oscillation amplitude decays, not just how much the first peak overshoots.

If one underdamped mode dominates, take successive same-sign peaks measured relative to equilibrium:

$$d=\ln\left(\frac{|a_n|}{|a_{n+1}|}\right),\qquad
\zeta=\frac{d}{\sqrt{4\pi^2+d^2}}$$

d is log decrement. Same-sign matters because these peaks are one full period apart. Using adjacent positive/negative extrema with this formula would mix up a half-period and a full period.

The assumptions matter too: a changing equilibrium, several overlapping modes, clipping, or peaks near numerical noise can make this misleading. Remove the equilibrium offset and state the fitted window.

Prony fitting instead fits a linear recurrence to the samples and estimates modal poles. It can work without clearly separated peaks, but model order, transients, and noise still matter.

The existing `0.3-zeta-sweep.png` uses **Prony**, not log decrement. The regression harness checks log decrement on a synthetic signal with known ζ = 0.1. That tests the measuring tool; it is not yet a comparison of both methods on every rocket scenario.

takeaway: use the poles to predict damping, and a justified fit to measure it. Agreement is useful only if the fit's assumptions hold.

Connected: [Phase 0.3 No. 3 System Poles 7.25.26](Phase%200.3%20No.%203%20System%20Poles%207.25.26.md) · [Phase 0.3 No. 17 Finding the Stability Boundary](Phase%200.3%20No.%2017%20Finding%20the%20Stability%20Boundary.md) · [Phase 0.3 No. 20 Why the First Damping Prediction Failed](Phase%200.3%20No.%2020%20Why%20the%20First%20Damping%20Prediction%20Failed.md)

## Graph-by-graph analysis

[zeta-sweep](../../analysis/phase-0.3-graphs.md#02-zeta-sweep), [lag-corrected-amplitude](../../analysis/phase-0.3-graphs.md#17-lag-corrected-amplitude).
