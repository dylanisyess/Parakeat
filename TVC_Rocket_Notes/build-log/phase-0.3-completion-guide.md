# Phase 0.3 completion guide — reviewed 2026-09-25

Assistant review of Dylan's proposed remaining concepts 13–25. This is a correction/checklist document, not a substitute for Dylan's own explanations. See [2026-09-25-project-review](2026-09-25-project-review.md) for the overarching project assessment.

## Corrected concepts

| No. | Keep / change | Correct topic and evidence |
| --- | --- | --- |
| 13 | Rewrite conclusion | Describing functions: equivalent gain at the clamp input, harmonic assumptions, phase/magnitude balance, and limitations for sampled nonlinear orbits. Do not claim amplitude cancels from the full balance. Use the amplitude figures and supporting LC traces. |
| 14 | Keep experiment, narrow conclusion | Small-signal instability versus finite-amplitude behavior. The tested IC sweep supports local instability above the sampled boundary and decay for tested ICs at wn=110. It does not classify the bifurcation globally or exclude every subcritical branch. |
| 15 | Rename and remap | Growing oscillations in the ideal one-axis model at wn=140. Use the lower-right panel of `0.3-lc-traces.png` and non-settled points in `0.3-amp-vs-omega.png`. Neither one run nor the amplitude-collapse figure establishes an exact tumbling boundary. |
| 16 | Keep with assumptions | Log decrement measures modal damping from same-sign peak amplitudes about equilibrium, once one oscillatory mode dominates. Compare with Prony. The existing zeta-sweep figure shows Prony results, not a log-decrement comparison. |
| 17 | Keep, replace evidence hierarchy | Envelope fitting versus amplitude tripwires, together with numerical convergence and exact sampled eigenvalues. `0.3-onset-window.png` is historical evidence with outdated interpretation; pair it with the exact sampled-data figure. Fitting alone did not resolve the onset discrepancy. |
| 18 | Keep, correct mapping | Matched lag/no-lag control arms. `0.3-baseline-lag.png` is wn=6. The wn=132 comparison is in `limit_cycle.py` section 2, not that figure. A matched pair isolates lag within the numerical model; convergence is still needed to exclude lag-dependent numerical error. |
| 19 | Keep method, qualify figure | Scaling checks using independent measurements, uncertainties and residuals. `0.3-wncrit-vs-invtau.png` plots the analytic identity 2*zeta/tau. Its title's measured slope 1.44 is hard-coded, not fitted from time-domain points by the generating function. Do not present this plot as independent empirical validation. |
| 20 | Keep with precise outcome | Failed naive damping prediction and the near-crossover baseline. Use baseline, zeta sweep, and formula-comparison figures together. Current baseline overshoot changes 0.456971 to 0.462036 degrees (~1.11% relative increase). Historical predictions must be labelled as such. |
| 21 | Replace superseded result | Clamp ordering, firmware-clamp duration, and delivered near-rail duration. Default clamp-then-lag conditional-AW run: clamp time 111.5 to 133 ms; near-rail time 114 to 91.5 ms. The old +11 ms result was identified in the decision log as coming from the other model ordering. |
| 22 | Keep, remove absolute language | Both envelope figures: reported recoverable counts lose ~0.7% at wn=6 and ~11.0% at wn=40 under their respective matched comparisons. Small cost in one grid is not zero cost or a universal speed threshold. |
| 23 | Keep as qualified evidence | Changing controller period changes observed orbit structure. Stored results support periods ~0.05108 s versus ~0.198–0.294 s at fixed wn=126 (~3.88–5.76x). This supports sampling dependence; establish locking using recurrence at controller ticks and plant-step refinement, not merely a rational approximation to measured period. |
| 24 | Keep formula, specify model, remap | For the ideal double integrator with tau=0, positive-gain sampled PD and exact ZOH: wn_crit = min(4*zeta/h, 1/(zeta*h)), h=dt_ctrl. Branches cross at zeta=0.5. This is NOT the first-order-servo formula. It is checked in section 2 and regression tests; `0.3-ridge-and-p3refit.png` instead belongs to amplitude interpretation. |
| 25 | Keep, define the ratio | Exact sampled boundary versus lumped tau_eff. At tau=10.6 ms, h=1 ms, zeta=.7: continuous boundary 132.0755; tau+h/2 estimate 126.1261; exact sampled boundary 116.2915 rad/s. The approximation underestimates the sampling-induced reduction (15.784 versus 5.949 rad/s) by ~2.65x. It overestimates the boundary itself by ~8.46%; the boundary is not wrong by a factor of 2.7. |

## All 18 curated Phase 0.3 figures accounted for

Names below have prefix `0.3-` and suffix `.png`, under `TVC_Rocket_Notes/figures/`.

| Figure | Main writeup / disposition |
| --- | --- |
| baseline-lag | 18 / 20: matched low-speed baseline and overshoot comparison |
| zeta-sweep | 16 / 20: damping crossover; existing measurements are Prony |
| zeta-eff-formulas | 20: omitted term, approximation validity, exact cubic modes |
| wn-sweep | Practical derived-gain feasibility; distinguish finite-window settling, continuous modes, and sampled onset; revise mixed-model labels |
| wncrit-vs-invtau | 19: analytic scaling illustration; remove unsupported empirical title or supply measured data |
| onset-window | 17: historical classification experiment; revise before citing as current stability evidence |
| onset-vs-invtaueff | 17 / 25; sampling-only arms support discussion of 24, but no dedicated two-branch plot |
| windup-lag | 21: use corrected clamp/rail measurements |
| envelope-lag | 22: baseline-speed recoverable grid |
| envelope-fast | 22: aggressive-gain recoverable grid |
| sigma-vs-theta0 | 14 / 17: fitted growth versus initial angle; do not treat near-zero/noise-floor hysteresis fits as conclusive |
| lc-traces | 13 / 15 / 23: periodic-looking state traces, IC dependence, growing comparison |
| amp-vs-deltamax | 12 / 13: approximate scaling; fitted slope ~0.932. Frequency varies roughly 44–55 rad/s, so the existing absolute invariance title is too strong |
| amp-vs-omega | 12 / 13 / 15: measured-frequency amplitude relation; separate growing from settled runs; association alone is not proof of exclusive causation |
| amp-collapse | 12 / 13: historical normalization and circularity post-mortem; section 7 explicitly withdraws the circular frequency-substituted interpretation |
| ridge-and-p3refit | 12 / 13: direct normalized acceleration/amplitude relationship and restricted refit; not the two-branch stability result |
| lag-corrected-amplitude | 12 / 13: servo attenuation; distinguish peak amplitude from fundamental amplitude and qualify near-onset cases |
| mode-locking | 23: sampling dependence and candidate orbit locking, with convergence qualifications |

The proposed filename mapping omitted `wn-sweep` and `envelope-lag` explicitly, and misassigned `ridge-and-p3refit` and `amp-collapse`. There is no one-figure/one-concept requirement. `decisions/limit-cycles.md` does not currently exist; create it later only for consolidated decisions, with links to Dylan's learning notes.

## Two essential additions

**Numerical convergence versus physical timing.** Hold gains, initial conditions, tau and controller period fixed. Refine only the plant integration step, with integer steps per control tick. Compare linear onset/growth to the exact sampled model. For nonlinear claims, compare amplitude, frequency, clamp activity and state recurrence. A threshold like dt <= tau/10 alone does not establish accuracy. Keep unresolved nonlinear behavior explicitly provisional.

**Close the loop back to derived gains.** For a candidate gain set, record assumed vehicle parameters, controller structure (PD or PID), actuator model, sample period, actual poles, nonlinear response and the acceptance criteria. Cubic PD analysis does not validate the fourth-order PID experiments. Phase 0.3 should end with an understandable gain recommendation and its scope, not simply a catalogue of oscillations.

## Fix order

1. **Consolidate documentation first.** Mark old onset conclusions and circular amplitude claims as superseded. Correct No. 7/7b's universal decay-bound claims, No. 9's timing statements, No. 11's absolute anti-windup claim, and No. 12's amplitude-cancellation and blanket detuning claims. Preserve original observations as dated history.
2. **Make claims reproducible.** Give each active figure a source function, configuration (including both time steps), metric definition, output data, and status. Retain per-experiment result files; the current `out/limit_cycle.json` contains only a subset of sections, so it cannot substantiate every historical numeric claim by itself.
3. **Repair the measurement path.** Use demonstrably unclipped ICs for linear onset, report fit failures as unknown rather than stable, handle numerical noise floors in hysteresis, and report 'not settled within the run' rather than 'never settles.' Align timestamp/state conventions before quoting precise crossing times. Use a consistent near-rail tolerance: the current windup legend uses 99% of the rail while its shading uses a different near-exact threshold.
4. **Run focused convergence checks.** Validate the baseline, relevant practical gains, and nominal sampled boundary first. Refine nonlinear orbit claims only if keeping them as headline results. Do not turn every optional nonlinear question into a blocker for 0.4.
5. **Regenerate only affected figures, then write the analyses.** Explain prediction, observation, mechanism, limits and gain-design consequence. Keep old versions identifiable as historical results.
6. **Add future roadmap gates.** In 0.4 distinguish thrust-only variation from mass/CG/inertia variation and define burnout behavior. In 0.7 model accelerometer specific force during acceleration. Before free flight add coupled attitude/translation/roll behavior, hardware identification and timing, uncertainty tests, flight-state/recovery logic, and separate hopper requirements. These are staged additions, not all prerequisites for finishing 0.3.

## Checks performed for this guide

Inspected all 18 figures across the project review and this follow-up, along with their generating code and available saved outputs. Reran the baseline and conditional-anti-windup lag/no-lag cases to verify the numbers above. The prior full regression run passed 26/26; exhaustive sweeps and new convergence experiments were not rerun here. No simulation code or existing personal learning notes were modified.

For describing-function assumptions and the distinction between input amplitude and reference/output amplitude, see [MathWorks describing-function analysis](https://www.mathworks.com/help/slcontrol/ug/describing-function-analysis-of-nonlinear-simulink-models.html).
