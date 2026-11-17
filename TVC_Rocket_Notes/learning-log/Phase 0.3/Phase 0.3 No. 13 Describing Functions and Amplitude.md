# Describing Functions and Amplitude

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

A describing function replaces a nonlinear clamp with an approximate gain for one sinusoidal input. The important part is **which amplitude** we are talking about.

Let B be the amplitude going INTO the clamp. A is the rocket's attitude amplitude. They are not interchangeable, because the PD controller sits between attitude and the clamp.

For a deeply clipped sinusoid, the clamp output looks approximately like a square wave. Its fundamental has amplitude 4δ_max/π, so:

$$N(B) \approx \frac{4\delta_{max}}{\pi B}$$

Harmonic balance is:

$$1 + N(B)G(j\omega)=0$$

G is the rest of the loop, with the negative-feedback sign handled by the equation. Substitution does **not** make amplitude disappear. It gives:

$$B=-\frac{4\delta_{max}}{\pi}G(j\omega)$$

Basically, phase can select a candidate frequency, then magnitude gives a candidate amplitude. My earlier No. 12 explanation mixed up the constant output fundamental with cancellation of B from the entire balance.

The related acceleration estimate is:

$$A\omega^2 \approx \frac{(4/\pi)k\delta_{max}}{\sqrt{1+(\omega\tau)^2}}$$

This assumes small gimbal angles, deep clipping, and a mostly sinusoidal attitude response. A here is fundamental amplitude, not automatically the measured peak. Higher harmonics still exist. Using sin(δ_max) instead is only an approximate correction: sine acts on the moving servo output, so it cannot generally be factored out as one constant.

**What the graphs mean:** `0.3-amp-vs-deltamax.png` and `0.3-amp-vs-omega.png` explore scaling. `0.3-lag-corrected-amplitude.png` adds servo attenuation. `0.3-amp-collapse.png` is historical: substituting measured frequency throughout the design-frequency formula also changes the fixed gains in the interpretation. The resulting ratio is a constant multiple of Aω²/α_max, not independent validation; frequency itself was measured from the trace. `0.3-ridge-and-p3refit.png` revisits that issue; it is not a stability-boundary plot.

takeaway: this is an approximation to test, not proof that an attracting periodic orbit exists. Lowering gains can change switching times and stability, so the old “detuning cannot save it” conclusion was too strong.

Connected: [Phase 0.3 No. 12 Limit Cycles](Phase%200.3%20No.%2012%20Limit%20Cycles.md) · [Phase 0.3 No. 15 Growing Oscillations](Phase%200.3%20No.%2015%20Growing%20Oscillations.md) · [Phase 0.3 No. 23 Sampling and Candidate Mode Locking](Phase%200.3%20No.%2023%20Sampling%20and%20Candidate%20Mode%20Locking.md)

## Graph-by-graph analysis

[lc-traces](../../analysis/phase-0.3-graphs.md#12-lc-traces), [amp-vs-deltamax](../../analysis/phase-0.3-graphs.md#13-amp-vs-deltamax), [amp-vs-omega](../../analysis/phase-0.3-graphs.md#14-amp-vs-omega), [amp-collapse](../../analysis/phase-0.3-graphs.md#15-amp-collapse), [ridge-and-p3refit](../../analysis/phase-0.3-graphs.md#16-ridge-and-p3refit), [lag-corrected-amplitude](../../analysis/phase-0.3-graphs.md#17-lag-corrected-amplitude).
