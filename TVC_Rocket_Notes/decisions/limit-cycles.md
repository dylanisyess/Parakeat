# Limit cycles and other nonlinear-orbit findings — PROVISIONAL

**Status (Phase 0.3 close-out, 2026-11-17): every finding on this page is PROVISIONAL.**
None of them is a Phase 0.3 result, and none should be used to choose gains.
Proving them is optional future work, not a gate for Phase 0.4.

Learning-note history: [No. 12 Limit Cycles](../learning-log/Phase%200.3/Phase%200.3%20No.%2012%20Limit%20Cycles.md),
[No. 13](../learning-log/Phase%200.3/Phase%200.3%20No.%2013%20Describing%20Functions%20and%20Amplitude.md),
[No. 15](../learning-log/Phase%200.3/Phase%200.3%20No.%2015%20Growing%20Oscillations.md),
[No. 23](../learning-log/Phase%200.3/Phase%200.3%20No.%2023%20Sampling%20and%20Candidate%20Mode%20Locking.md).
Validation record: [phase-0.3-validation](../phase-0.3-validation.md).

## What was observed (PD, Ki = 0, ±5° clamp, τ = 10.6 ms, 1 kHz controller)

| Observation | Where | Status |
|---|---|---|
| Above the linear boundary, a run from θ₀ = 1° settles to a flat-looking oscillation at wn = 125: mean peak 0.3965°, peak spacing 142 controller ticks (44.25 rad/s, not wn) | `limit_cycle.s4/s5`, tests D4a–d | **PROVISIONAL** |
| At wn = 125, θ₀ = 0.002° and θ₀ = 1° end with different late-window amplitudes (0.2945° vs 0.3965°) | `s5`, test D5 | **PROVISIONAL** — not shown to be distinct *attracting* orbits |
| At wn = 140 the amplitude keeps growing to t = 300 s while A·ω² stays near 14.8 rad/s² | `s4/s5`, tests D6a–b | **PROVISIONAL** |
| Late amplitude scales roughly with δ_max (spread 3.8 % for 0.5–2°) | `s4/s7`, test D7 | **PROVISIONAL** |
| Orbit period changes with controller period and sits near integer tick counts ("mode locking") | `s8`, `0.3-mode-locking.png` | **PROVISIONAL** |
| Describing-function / bounded-torque amplitude relations | `s4/s7/s7r`, notes 12–13 | **PROVISIONAL** interpretation |

## Why provisional

1. **What was measured cannot establish an orbit.** A flat fitted envelope, a constant mean peak and a near-integer period show that one scalar output looked periodic in one window. A limit cycle needs **full-state recurrence**: θ, ω and δ_servo returning to the same point at the same controller phase. It must also be **isolated and attracting**, meaning nearby states converge back to it. Neither was tested. "Distinct orbits" (D5) is therefore two different late-window amplitudes, nothing more.
2. **The runs were plant-step biased.** The convergence study ([results](../results/phase-0.3/convergence.json)) shows that the simulator's *own* linear stability boundary at a 1 ms controller is 119.97 rad/s at dt = 0.2 ms (section 3) and 118.09 at dt = 0.1 ms (sections 4–8). The exact boundary is 116.29. Small-signal growth is far too low: at wn = 120 the sim gives σ = +0.009 s⁻¹ (dt = 0.2 ms) or +0.52 (0.1 ms), against an exact +1.03 s⁻¹. At wn = 125 it gives +1.88 against +2.41. These orbits grow out of that linear instability, so amplitude, period and the wn band where oscillations look bounded are all expected to move with dt. The band near onset (wn ≈ 116–120) was partly *inside* the sim's numerically stabilised region.
3. **Some controller periods were mislabelled.** Before the validation, `simulate()` silently rounded a non-integer `dt_ctrl/dt`. In the section-5 table "width of the bounded band vs control rate" (plant dt = 0.2 ms), the rows labelled 0.5, 0.25 and 0.1 ms actually ran 0.4, 0.2 and 0.2 ms. The section-2 "nominal 1 ms" arm ran 0.98958 ms (38 steps of 1/38400 s); that arm was fixed and re-run. Non-integer ratios now raise an error.
4. **Not re-run under the validated tooling.** Sections 3–8 and their figures predate the measurement fixes (controller-instant sampling, fit status, exact clamp flag). Only section 2, the linear onset, was re-run. The D4–D7 regression pins were re-pinned at controller samples and gave the same values to 6 digits, but a regression pin is not validation.

## What would promote a finding (optional future work)

- Fixed-controller plant-step convergence at dt = Tc/32 and Tc/64, with Richardson, for amplitude, period and the onset of bounded oscillation.
- Full-state recurrence at controller ticks: a Poincaré map at a fixed tick phase, with the return error reported.
- Attraction: perturb the settled state in all three state directions and show return. For "distinct orbits", also show each perturbed run returns to its own amplitude.
- A pre-registered prediction (for example a describing-function amplitude) compared with the converged result.

## Decision

Keep the code (`sim/limit_cycle.py`) and the figures as **exploratory, provisional** material. Phase 0.3 conclusions rest only on the linear sampled-data results and the reproduced headline comparisons in [phase-0.3-validation](../phase-0.3-validation.md). The safety-relevant takeaway still stands without any orbit claim: above the exact sampled boundary the small-signal loop grows until the ±5° clamp is active, and then the vehicle is in a saturated oscillation whose size this simulation does not yet pin down.
