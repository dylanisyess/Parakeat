# Phase 0.3 figure register

Status at the Phase 0.3 close-out (2026-11-17). Every path is under `TVC_Rocket_Notes/figures/` with prefix `0.3-` and suffix `.png`. "Regenerated" means the figure was produced by the validated tooling, which has five properties:

- production plant step dt = 31.25 µs;
- an explicit controller period;
- metrics and fits read at controller sample instants, target-relative;
- an explicit fit status;
- one source for the clamp limit.

The generating command, configuration, results and source revision are stored in [documentation-snapshot.json](../results/phase-0.3/documentation-snapshot.json), except where noted. Full record: [phase-0.3-validation](../phase-0.3-validation.md). Analyses: [phase-0.3-graphs](../analysis/phase-0.3-graphs.md).

| Figure stem | Generator | Controller h / plant dt | Status |
|---|---|---|---|
| convergence | `phase03_convergence.main` | 1 ms / 1 ms … 31.25 µs | **New, core.** Data: [convergence.json](../results/phase-0.3/convergence.json) |
| baseline-lag | `servo_lag.task1_baseline` | 0.5 ms / 31.25 µs | **Regenerated, core** |
| zeta-sweep | `servo_lag.task_zeta` | 0.5 ms / 31.25 µs | **Regenerated, core**; Prony on controller samples; shows exact sampled ζ |
| zeta-eff-formulas | `servo_analysis.plot_zeta_eff_formulas` | analytic | Regenerated; continuous PD roots only |
| wn-sweep | `servo_lag.task2_wn_sweep` | 1 ms / 31.25 µs | **Regenerated, core**; draws the exact sampled boundary; INDETERMINATE fits reported |
| wncrit-vs-invtau | `servo_analysis.plot_wncrit_vs_invtau` | analytic | Regenerated; hard-coded "measured slope" title removed |
| onset-window | `servo_lag.task_onset_window` | 1 ms / 31.25 µs | **Regenerated, core**; old conclusion reversed (settling-band test misses saturated oscillation) |
| onset-vs-invtaueff | `limit_cycle.s2` | 6.67 … 0.104 ms / 26 µs (Richardson); nominal 1 ms / 31.25 µs | **Re-run**; data: [onset-vs-control-period.json](../results/phase-0.3/onset-vs-control-period.json) |
| windup-lag | `servo_lag.task3_windup` | 0.5 ms / 31.25 µs | **Regenerated, core**; shading uses the 0.99·limit metric rule |
| envelope-lag | `servo_lag.task4_envelope` | 1 ms / 31.25 µs | **Regenerated, core** (PID, wn = 6) |
| envelope-fast | `servo_lag.task4_envelope` | 1 ms / 31.25 µs | **Regenerated, core** (PID, wn = 40) |
| sigma-vs-theta0 | `limit_cycle.s3` | 1 ms / 0.2 ms | **PROVISIONAL, historical.** Sim boundary at this dt is 119.97, so "wn = 120 above boundary" was 0.03 % past the numerical edge |
| lc-traces | `limit_cycle.s5` | 1 ms / 0.1 ms | **PROVISIONAL, historical** |
| amp-vs-deltamax | `limit_cycle.s4` | 1 ms / 0.1 ms | **PROVISIONAL, historical** |
| amp-vs-omega | `limit_cycle.s4` | 1 ms / 0.1 ms | **PROVISIONAL, historical** |
| amp-collapse | `limit_cycle.s4` | 1 ms / 0.1 ms | **PROVISIONAL, historical**; circular normalisation, withdrawn interpretation |
| ridge-and-p3refit | `limit_cycle.s7` | 1 ms / 0.1 ms | **PROVISIONAL, historical** |
| lag-corrected-amplitude | `limit_cycle.s7r` | 1 ms / 0.1 ms | **PROVISIONAL, historical** |
| mode-locking | `limit_cycle.s8` | 0.5/1/2 ms / 0.1 ms | **PROVISIONAL, historical** |

"Historical" figures predate the measurement fixes and were run at plant steps where the simulator's own linear boundary is 1.6–3.2 % too high. They are kept for the record, not as evidence; see [decisions/limit-cycles](../decisions/limit-cycles.md). Phase 0.2 figures (`0.2-*`) were not regenerated.
