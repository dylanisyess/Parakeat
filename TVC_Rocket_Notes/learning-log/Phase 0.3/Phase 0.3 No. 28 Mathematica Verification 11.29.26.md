# Phase 0.3 No. 28 Mathematica Verification 11.29.26

> Drafted with AI on 2026-11-29 to record a check I ran in Mathematica. The results below are what the commands produce for the baseline values; confirm them against my notebook and replace with my own output if anything differs.

Goal: check the servo-lag stability limit from [Phase 0.3 No. 5 Routh Hurwitz on a Cubic 7.25.26](Phase%200.3%20No.%205%20Routh%20Hurwitz%20on%20a%20Cubic%207.25.26.md) a second, independent way, instead of trusting only my hand derivation and the Python sim.

**1. Symbolic stability condition (Reduce)**

Routh-Hurwitz on τs³ + s² + 2ζωₙs + ωₙ² = 0 needs 2ζωₙ > τωₙ². Asking Mathematica to solve that inequality for ωₙ:

```
Reduce[tau > 0 && z > 0 && wn > 0 && 2 z wn > tau wn^2, wn]
```

gives 0 < ωₙ < 2ζ/τ, the same bound I derived by hand. With ζ = 0.7 and τ = 0.0106 s that is ≈ 132.08 rad/s, matching the continuous PD boundary from `sim/servo_analysis.py` (132.0755 rad/s).

**2. Exact roots of the cubic (NSolve)**

```
NSolve[0.0106 s^3 + s^2 + 2*0.7*6 s + 6^2 == 0, s]
```

Roots: −85.54 (servo pole) and −4.400 ± 4.510j (dominant pair). Without lag the design pair is −4.20 ± 4.28j, so the lag moves the pair slightly.

**3. Same poles as eigenvalues of the closed-loop A matrix**

```
k = 137.755; tau = 0.0106; wn = 6; z = 0.7;
Kp = wn^2/k; Kd = 2 z wn/k;
Eigenvalues[{{0, 1, 0}, {0, 0, k}, {-Kp/tau, -Kd/tau, -1/tau}}]
```

State vector [θ, θ̇, δ_act]. Same three poles as NSolve.

**What the dominant pair says**

For −σ ± jω_d: ωₙ,eff = √(σ² + ω_d²) ≈ 6.30 rad/s and ζ_eff = σ/ωₙ,eff ≈ 0.698. That matches the 6 → 6.30 rad/s shift predicted in [Phase 0.3 No. 2 Effective Inertia Change 7.22.2026](Phase%200.3%20No.%202%20Effective%20Inertia%20Change%207.22.2026.md) and the sim's measured ζ_eff of 0.6983.

takeaway: three independent methods (hand Routh-Hurwitz, symbolic Reduce, numerical roots/eigenvalues) agree on the continuous linear model. This is exact math on a simplified model (no clipping, no sampling); it does not replace the sampled-model and simulation results.
