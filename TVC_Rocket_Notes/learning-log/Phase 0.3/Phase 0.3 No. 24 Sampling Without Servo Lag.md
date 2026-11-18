# Sampling Without Servo Lag

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

Even an instant servo does not make a sampled controller continuous. The command is still held between updates.

For τ = 0, let h be the controller period and use exact integration of the double integrator over that hold:

$$
M=\begin{bmatrix}
1-\frac12 h^2 kK_p & h-\frac12 h^2 kK_d\\
-hkK_p & 1-hkK_d
\end{bmatrix}
$$

The eigenvalues of M must lie inside the unit circle. With positive gains Kp = ω_n²/k and Kd = 2ζω_n/k, the conditions reduce to:

$$\omega_n<\frac{4\zeta}{h},\qquad\omega_n<\frac{1}{\zeta h}$$

So:

$$\omega_{n,crit}=\min\left(\frac{4\zeta}{h},\frac{1}{\zeta h}\right)$$

The branches cross at ζ = 0.5. Below it the first condition binds; above it the second does. This is why the regression checks use both ζ = 0.4 and ζ = 0.7.

This formula is specifically for **zero servo lag**, sampled PD, and an ideal small-angle plant. It is not the formula for τ = 10.6 ms. Adding the servo means using the three-state sampled transition matrix.

takeaway: removing actuator lag does not remove sample-and-hold dynamics. The two imperfections need separate tests.

Connected: [Phase 0.3 No. 3 System Poles 7.25.26](Phase%200.3%20No.%203%20System%20Poles%207.25.26.md) · [Phase 0.3 No. 25 Why Effective Delay Was Not Enough](Phase%200.3%20No.%2025%20Why%20Effective%20Delay%20Was%20Not%20Enough.md)

## Graph-by-graph analysis

[onset-vs-invtaueff](../../analysis/phase-0.3-graphs.md#07-onset-vs-invtaueff).
