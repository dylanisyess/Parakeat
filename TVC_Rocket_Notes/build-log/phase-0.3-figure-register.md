# Phase 0.3 figure register

Reviewed against source code on 2026-11-17. All paths below are under `TVC_Rocket_Notes/figures/`, with prefix `0.3-` and suffix `.png`. These are existing artifacts, not figures regenerated in this documentation pass. Exact run metadata and tracked result files remain a closeout task; source functions identify how to recover them. All 18 images were visually inspected in the follow-up pass. [Individual analyses](../analysis/phase-0.3-graphs.md) give setup, observations, explanation and limits for every figure. Baseline, damping and windup scalars were rerun using the [snapshot generator](../../sim/phase03_snapshot.py); full sweep reproduction remains open.

| Figure stem | Generator | Writeup(s) | Current evidence status / action |
|---|---|---|---|
| baseline-lag | `servo_lag.task1_baseline` | 18, 20 | Core; scalars rerun; wn=6, PD, dt=h=.5 ms |
| zeta-sweep | `servo_lag.task_zeta` | 16, 20 | Core; Prony measurements rerun, not log-decrement comparison; qualify first-order crossover |
| zeta-eff-formulas | `servo_analysis.plot_zeta_eff_formulas` | 20, 27 | Continuous PD root/approximation comparison, not sampled validation |
| wn-sweep | `servo_lag.task2_wn_sweep` | 17, 27 | Core; reconcile timing, finite-window labels, and continuous versus sampled criteria |
| wncrit-vs-invtau | `servo_analysis.plot_wncrit_vs_invtau` | 19 | Analytic illustration; unsupported measured-slope title needs removal or evidence |
| onset-window | `servo_lag.task_onset_window` | 17, 25 | Historical/superseded interpretation; clipped linear inputs and old boundary labels need repair or retirement |
| onset-vs-invtaueff | `limit_cycle.s2` / `_plot_s2` | 17, 24, 25 | Later sampled comparison; retain underlying per-run data and validate fit failures |
| windup-lag | `servo_lag.task3_windup` | 21 | Core; PID scalars rerun; fix 99% near-rail versus shading mismatch |
| envelope-lag | `servo_lag.task4_envelope` | 22 | Core; PID, wn=6, dt=h=1 ms; historical count 2617→2598, rerun needed |
| envelope-fast | `servo_lag.task4_envelope` | 22 | Core stress comparison; PID, wn=40, dt=h=1 ms; historical count 2617→2330, rerun needed |
| sigma-vs-theta0 | `limit_cycle.s3` / `_plot_s3` | 14, 17 | Exploratory; local growth and tested ICs, no global bifurcation classification |
| lc-traces | `limit_cycle.s5` / `_plot_s5` | 13, 15, 23 | Exploratory; periodic-looking and growing cases at stated discretization |
| amp-vs-deltamax | `limit_cycle.s4` / `_plot_s4` | 13 | Exploratory; approximate scaling, not absolute frequency invariance |
| amp-vs-omega | `limit_cycle.s4` / `_plot_s4` | 13, 15 | Exploratory; distinguish growing from settled runs and peak from fundamental |
| amp-collapse | `limit_cycle.s4` / `_plot_s4` | 13 | Historical circular normalization; do not cite as independent validation |
| ridge-and-p3refit | `limit_cycle.s7` / `_plot_s7` | 13 | Restricted reanalysis; not the sampling-only two-branch boundary |
| lag-corrected-amplitude | `limit_cycle.s7r` / `_plot_s7r` | 13 | Approximate servo-attenuation interpretation; near-onset and harmonic qualifications |
| mode-locking | `limit_cycle.s8` / `_plot_s8` | 23, 26 | Provisional sampling dependence; fixed-controller plant-step sensitivity unresolved |

Note numbers link through [phase-0.3-index](../learning-log/phase-0.3-index.md). Current core baseline/windup runners use dt_ctrl=0, meaning the controller period follows the plant step. Explicitly fix the physical period before refining the plant step. The envelope runner uses dt=h=1 ms, an exception to the baseline/windup 0.5 ms setting. `limit_cycle.py` uses section-specific timing; record it per experiment rather than assigning one timing configuration to every figure.

For every promoted result, retain: generating command/function, source revision, actual controller type/gains, physical constants, initial states, tau, effective dt_ctrl, dt_plant, run and fit windows, metric definitions, validity/uncertainty, and result-file path. The existing ignored aggregate JSON is not sufficient provenance for all 18 plots.
