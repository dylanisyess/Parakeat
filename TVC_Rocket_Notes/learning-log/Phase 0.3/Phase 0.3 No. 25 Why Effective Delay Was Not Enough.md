> [!note] Phase 0.3 close-out — 2026-11-17
> The simulator now reproduces the exact sampled boundary 116.29 rad/s (Richardson, −0.001 %), confirming the ≈2.65× ratio at h = 1 ms; the ratio is 2.79× at 0.5 ms and 2.43× at 2 ms. See [phase-0.3-validation](../../phase-0.3-validation.md).

# Why Effective Delay Was Not Enough

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

The approximation τ_eff = τ + h/2 lumps the servo's low-frequency phase lag and the sample-and-hold's phase lag into one delay-like number. It is useful intuition, but replacing τ with it in the cubic boundary is not an exact calculation.

For ζ = 0.7, τ = 0.0106 s, h = 0.001 s:

| Model | Boundary in design ω_n |
|---|---:|
| Continuous PD + servo | 132.0755 rad/s |
| Substitute τ + h/2 | 126.1261 rad/s |
| Exact sampled PD + servo | 116.2915 rad/s |

The exact sampled model uses x = [θ, ω, δ_servo]. Integrate the linear plant over one held command to get A_d and B_d, then close the loop:

$$x_{n+1}=(A_d-B_dK)x_n,\qquad K=[K_p,K_d,0]$$

The minus sign is negative feedback. Positive δ produces positive pitch torque by definition, so a positive angle error relative to zero needs a negative correction. Reversing the hardware mapping reverses that feedback.

Stability is lost when an eigenvalue reaches magnitude 1. At the nominal boundary the ringing frequency is 121.1798 rad/s, different from the gain-design ω_n.

The approximation misses the boundary by about 8.46%. The **reduction from the continuous boundary** is underestimated by about 2.65×: 15.784 versus 5.949 rad/s. Saying the boundary itself is wrong by 2.7× mixes up those quantities.

takeaway: use the sampled matrix for the sampled stability claim. Use τ_eff to explain low-frequency intuition, with its limits stated.

Connected: [Phase 0.3 No. 9 τ_eff, sample and hold 7.25.26](Phase%200.3%20No.%209%20%CF%84_eff%2C%20sample%20and%20hold%207.25.26.md) · [Phase 0.3 No. 17 Finding the Stability Boundary](Phase%200.3%20No.%2017%20Finding%20the%20Stability%20Boundary.md) · [Phase 0.3 No. 24 Sampling Without Servo Lag](Phase%200.3%20No.%2024%20Sampling%20Without%20Servo%20Lag.md) · [Phase 0.3 No. 26 Numerical Convergence vs Physical Timing](Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md)

## Graph-by-graph analysis

[wncrit-vs-invtau](../../analysis/phase-0.3-graphs.md#05-wncrit-vs-invtau), [onset-window](../../analysis/phase-0.3-graphs.md#06-onset-window), [onset-vs-invtaueff](../../analysis/phase-0.3-graphs.md#07-onset-vs-invtaueff).
