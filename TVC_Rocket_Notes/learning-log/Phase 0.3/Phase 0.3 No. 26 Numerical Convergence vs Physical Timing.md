> [!note] Phase 0.3 close-out — 2026-11-17
> The fixed-controller convergence study has now been run: first-order convergence to the exact sampled model, production dt = 31.25 µs. See [phase-0.3-validation](../../phase-0.3-validation.md).

# Numerical Convergence vs Physical Timing

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

There are three clocks/effects that are easy to mix up:

| Quantity | Meaning | Changing it does what? |
|---|---|---|
| τ | Physical servo time constant | Changes the actuator model |
| h = dt_ctrl | Controller update period | Changes when feedback acts |
| dt = dt_plant | Numerical integration step | Changes simulation accuracy |

To check numerical convergence, hold the first two fixed and refine ONLY dt. Also hold gains, initial conditions, and the measurement window fixed. Choose integer plant steps per controller tick so rounding does not silently change h.

The servo update is exact for a held target:

$$\delta_{next}=\delta+(1-e^{-dt/\tau})(u-\delta)$$

But the coupled rocket update is still semi-implicit Euler: update rate, then angle. Exact actuator integration does not make the whole simulator exact. The dt ≤ τ/10 guard is a starting heuristic, not evidence that errors are acceptably small.

For the core phase result, compare refined unclipped growth rates with log(|λ|)/h from the sampled matrix. For practical runs, compare overshoot, settling, clamp time, and recovery classification. State tolerances before judging agreement.

If keeping nonlinear orbit claims, also compare amplitude, frequency, and full-state recurrence. Retuning gains at each plant step can answer a separate normalized question, but it cannot demonstrate convergence of one fixed controller.

takeaway: repeatability tells me the program repeats. Convergence tells me whether the numerical approximation is approaching the model I meant to simulate.

Connected: [Phase 0.3 No. 17 Finding the Stability Boundary](Phase%200.3%20No.%2017%20Finding%20the%20Stability%20Boundary.md) · [Phase 0.3 No. 23 Sampling and Candidate Mode Locking](Phase%200.3%20No.%2023%20Sampling%20and%20Candidate%20Mode%20Locking.md) · [Phase 0.3 No. 27 Connecting Servo Lag Back to Gains](Phase%200.3%20No.%2027%20Connecting%20Servo%20Lag%20Back%20to%20Gains.md)

## Graph-by-graph analysis

[wn-sweep](../../analysis/phase-0.3-graphs.md#04-wn-sweep), [onset-vs-invtaueff](../../analysis/phase-0.3-graphs.md#07-onset-vs-invtaueff), [envelope-lag](../../analysis/phase-0.3-graphs.md#09-envelope-lag), [lc-traces](../../analysis/phase-0.3-graphs.md#12-lc-traces), [amp-vs-deltamax](../../analysis/phase-0.3-graphs.md#13-amp-vs-deltamax), [lag-corrected-amplitude](../../analysis/phase-0.3-graphs.md#17-lag-corrected-amplitude), [mode-locking](../../analysis/phase-0.3-graphs.md#18-mode-locking).
