# Phase 0.3 — servo lag and what it changed

**Status, 2026-11-17:** Phase 0.3 validated and closed; see [phase-0.3-validation](../phase-0.3-validation.md). Nonlinear orbit findings remain provisional. No hardware validation is claimed.

Phase 0.2 was “the actuator cannot give me that much.” Phase 0.3 adds “the actuator takes time to get there.” The useful connection is that a late correction changes the dynamics even before the command hits a limit.

## Read in this order

1. Original No. 1–6: delayed correction, effective inertia, third state, and continuous PD stability.
2. No. 20 and 18: why the baseline barely changed and how to compare it fairly.
3. No. 16, 14, 17, 24–26: measurement, local stability, sampling, and numerical accuracy.
4. No. 10–11 with corrections, then 21–22: clamp ordering, anti-windup, and recovery.
5. No. 27: connect the evidence back to gain choice and the next phase.
6. No. 12–13, 15, 19, 23: nonlinear extensions and what the plots do not prove.

New notes are AI-assisted drafts in the style of the existing learning log, not evidence that I have already understood or personally verified every statement.

## Connected notes

- [Phase 0.3 No. 1 Late Correction as an Energy Source 7.20.2026](Phase%200.3/Phase%200.3%20No.%201%20Late%20Correction%20as%20an%20Energy%20Source%207.20.2026.md)
- [Phase 0.3 No. 2 Effective Inertia Change 7.22.2026](Phase%200.3/Phase%200.3%20No.%202%20Effective%20Inertia%20Change%207.22.2026.md)
- [Phase 0.3 No. 3 System Poles 7.25.26](Phase%200.3/Phase%200.3%20No.%203%20System%20Poles%207.25.26.md)
- [Phase 0.3 No. 4 Introduction of Third Pole 7.24.26](Phase%200.3/Phase%200.3%20No.%204%20Introduction%20of%20Third%20Pole%207.24.26.md)
- [Phase 0.3 No. 5 Routh Hurwitz on a Cubic 7.25.26](Phase%200.3/Phase%200.3%20No.%205%20Routh%20Hurwitz%20on%20a%20Cubic%207.25.26.md)
- [Phase 0.3 No. 6 Kd Damping vs τKp Negative Damping 7.25.26](Phase%200.3/Phase%200.3%20No.%206%20Kd%20Damping%20vs%20%CF%84Kp%20Negative%20Damping%207.25.26.md)
- [Phase 0.3 No. 7 Pole Merging and When ζ_eff stops being meaningful 7.25.26](Phase%200.3/Phase%200.3%20No.%207%20Pole%20Merging%20and%20When%20%CE%B6_eff%20stops%20being%20meaningful%207.25.26.md)
- [Phase 0.3 No. 7b Servo Limited Decay-Rate Bound 7.25.26](Phase%200.3/Phase%200.3%20No.%207b%20Servo%20Limited%20Decay-Rate%20Bound%207.25.26.md)
- [Phase 0.3 No. 8 Nozzle Angle False Assumption 7.25.26](Phase%200.3/Phase%200.3%20No.%208%20Nozzle%20Angle%20False%20Assumption%207.25.26.md)
- [Phase 0.3 No. 9 τ_eff, sample and hold 7.25.26](Phase%200.3/Phase%200.3%20No.%209%20%CF%84_eff%2C%20sample%20and%20hold%207.25.26.md)
- [Phase 0.3 No. 10 Clamp Ordering 7.25.26](Phase%200.3/Phase%200.3%20No.%2010%20Clamp%20Ordering%207.25.26.md)
- [Phase 0.3 No. 11 Anti Windup Gating](Phase%200.3/Phase%200.3%20No.%2011%20Anti%20Windup%20Gating.md)
- [Phase 0.3 No. 12 Limit Cycles](Phase%200.3/Phase%200.3%20No.%2012%20Limit%20Cycles.md)
- [Phase 0.3 No. 13 Describing Functions and Amplitude](Phase%200.3/Phase%200.3%20No.%2013%20Describing%20Functions%20and%20Amplitude.md)
- [Phase 0.3 No. 14 Small Disturbances vs Large Disturbances](Phase%200.3/Phase%200.3%20No.%2014%20Small%20Disturbances%20vs%20Large%20Disturbances.md)
- [Phase 0.3 No. 15 Growing Oscillations](Phase%200.3/Phase%200.3%20No.%2015%20Growing%20Oscillations.md)
- [Phase 0.3 No. 16 Measuring Damping](Phase%200.3/Phase%200.3%20No.%2016%20Measuring%20Damping.md)
- [Phase 0.3 No. 17 Finding the Stability Boundary](Phase%200.3/Phase%200.3%20No.%2017%20Finding%20the%20Stability%20Boundary.md)
- [Phase 0.3 No. 18 Comparing Lag and No Lag](Phase%200.3/Phase%200.3%20No.%2018%20Comparing%20Lag%20and%20No%20Lag.md)
- [Phase 0.3 No. 19 Scaling Is Not Independent Validation](Phase%200.3/Phase%200.3%20No.%2019%20Scaling%20Is%20Not%20Independent%20Validation.md)
- [Phase 0.3 No. 20 Why the First Damping Prediction Failed](Phase%200.3/Phase%200.3%20No.%2020%20Why%20the%20First%20Damping%20Prediction%20Failed.md)
- [Phase 0.3 No. 21 Clamp Time vs Near Rail Time](Phase%200.3/Phase%200.3%20No.%2021%20Clamp%20Time%20vs%20Near%20Rail%20Time.md)
- [Phase 0.3 No. 22 What the Recoverable Envelope Means](Phase%200.3/Phase%200.3%20No.%2022%20What%20the%20Recoverable%20Envelope%20Means.md)
- [Phase 0.3 No. 23 Sampling and Candidate Mode Locking](Phase%200.3/Phase%200.3%20No.%2023%20Sampling%20and%20Candidate%20Mode%20Locking.md)
- [Phase 0.3 No. 24 Sampling Without Servo Lag](Phase%200.3/Phase%200.3%20No.%2024%20Sampling%20Without%20Servo%20Lag.md)
- [Phase 0.3 No. 25 Why Effective Delay Was Not Enough](Phase%200.3/Phase%200.3%20No.%2025%20Why%20Effective%20Delay%20Was%20Not%20Enough.md)
- [Phase 0.3 No. 26 Numerical Convergence vs Physical Timing](Phase%200.3/Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md)
- [Phase 0.3 No. 27 Connecting Servo Lag Back to Gains](Phase%200.3/Phase%200.3%20No.%2027%20Connecting%20Servo%20Lag%20Back%20to%20Gains.md)
- [Phase 0.3 No. 28 Mathematica Verification 11.29.26](Phase%200.3/Phase%200.3%20No.%2028%20Mathematica%20Verification%2011.29.26.md)

## Close-out checklist (2026-11-17)

Evidence for each ticked item: [phase-0.3-validation](../phase-0.3-validation.md).


- [x] Repair clipped “linear” onset inputs and failed-fit classification.
- [x] Resolve timestamp semantics and near-rail metric/plot inconsistency.
- [x] Save reproducible core results with configuration and both time steps.
- [x] Run focused fixed-controller convergence checks and preserve Phase 0.2 behavior.
- [x] Regenerate or explicitly retire stale figure interpretations.
- [x] Reconcile README, decision note, phase status, and code comments with final results.
- [ ] Review the explain-back questions in No. 27 before building further on new modeling choices.
- [ ] Review the draft PR, merge to main when its scope is ready, and record the actual merge SHA and validation outcome.

See [phase-0.3-completion-guide](../build-log/phase-0.3-completion-guide.md) for the earlier detailed review, [phase-0.3-closeout-review](../build-log/phase-0.3-closeout-review.md) for this pass, and [the validation checklist](../analysis/phase-0.3-validation.md) for remaining implementation work. Figure status and source locations are in [phase-0.3-figure-register](../build-log/phase-0.3-figure-register.md).

## Individual graph analyses

[All 18 figures: setup, observations, mechanism and limits](../analysis/phase-0.3-graphs.md). The concept notes now link to their individual graph sections. [Draft PR text](../build-log/phase-0.3-pr-description.md).
