> [!note] Phase 0.3 close-out — 2026-11-17
> Baseline numbers were regenerated at dt = 31.25 µs (h = 0.5 ms): overshoot 0.459761° → 0.465212° (+1.19 %). See [phase-0.3-validation](../../phase-0.3-validation.md).

# Comparing Lag and No Lag

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

To find the effect of lag, compare the same controller and initial state with τ = 0 and τ = 10.6 ms. Everything else stays fixed: gains, clamp, bias, controller period, plant step, and measurement window.

`0.3-baseline-lag.png` uses ω_n = 6 rad/s and a 10° initial disturbance. It is NOT the high-gain ω_n = 132 comparison from section 2 of `limit_cycle.py`.

The existing baseline runner uses a 0.5 ms plant step and leaves dt_ctrl at its default, so the effective controller period is also 0.5 ms. It is not the 1 ms controller configuration used for the nominal 116.2915 boundary.

The September review reported overshoot changing from 0.456971° to 0.462036°, about 1.11% relative increase. These are historical measurements at that setup, not a new run or a guarantee for other gains.

A matched pair isolates the lag change inside the numerical model. It does not eliminate numerical error. The lag arm could be more sensitive to the plant step than the no-lag arm.

takeaway: “only changed lag” is necessary for a fair comparison, but convergence is still needed before calling the difference a property of the intended physical model.

Connected: [Phase 0.3 No. 20 Why the First Damping Prediction Failed](Phase%200.3%20No.%2020%20Why%20the%20First%20Damping%20Prediction%20Failed.md) · [Phase 0.3 No. 22 What the Recoverable Envelope Means](Phase%200.3%20No.%2022%20What%20the%20Recoverable%20Envelope%20Means.md) · [Phase 0.3 No. 26 Numerical Convergence vs Physical Timing](Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md)

## Graph-by-graph analysis

[baseline-lag](../../analysis/phase-0.3-graphs.md#01-baseline-lag), [envelope-fast](../../analysis/phase-0.3-graphs.md#10-envelope-fast).
