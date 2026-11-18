> [!important] Superseded — 2026-11-17 close-out
> This checklist is retained as history. The completed audit, fixes, convergence study, reproductions and before/after numbers are in **[phase-0.3-validation](../phase-0.3-validation.md)**. Numbers quoted below are pre-fix values.

# Phase 0.3 — validation and remaining work (historical checklist)

**Status: implementation and documentation available; scientific closeout incomplete.** This page separates reproduced results from remaining validation. It does not claim flight readiness or a completed merge.

[Project overview](../../README.md) · [All 18 graph analyses](phase-0.3-graphs.md) · [Learning notes](../learning-log/phase-0.3-index.md)

## Evidence available

| Check | Outcome | Scope |
|---|---|---|
| Existing regression harness | 26/26 passed on 2026-11-17 | Pins behavior at configured steps; not a convergence study |
| Matched baseline | Overshoot 0.456971° without lag, 0.462036° with lag | PD, wn=6, zeta=.7, theta0=10°, dt=h=.5 ms |
| Conditional anti-windup | Clamp time 111.5→133 ms; near-rail time 114→91.5 ms | PID Ki=.3, theta0=30°, bias=.2 N·m, dt=h=.5 ms |
| Continuous PD boundary | 132.0755 rad/s | zeta=.7, tau=.0106 s, no clipping |
| Exact sampled PD boundary | 116.2915 rad/s | Same model with h=1 ms; critical ringing 121.1798 rad/s |
| Prony damping comparisons | Reproduced by snapshot generator | wn=6, theta0=2°, 6 s, dt=h=.5 ms |
| Envelope figures | Historical counts retained | Full grids not rerun in this documentation pass |
| Nonlinear orbit figures | Visually reviewed and qualified | Fixed-controller plant-step sensitivity remains unresolved |

The [snapshot](../results/phase-0.3/documentation-snapshot.json) stores actual configurations, results, runtime and source revision. Reproduce it with `python sim/phase03_snapshot.py`. The working tree was dirty when generated; the underlying simulation/control modules were not changed by the documentation pass.

The logger currently associates post-step states with interval-start timestamps. The report preserves that behavior and labels its limitations rather than silently changing dynamics. Near-rail means at least 99% of the travel limit. It is different from the raw command exceeding the firmware limit.

## Arithmetic and assertion review, 2026-11-17

The saved baseline overshoot increases by 0.00506491°, or 1.1084% relative to the no-lag value. In all six saved runs, the clipping fraction times the run duration agrees with the reported clipping time to within 10⁻¹² s. The envelope percentages in figures 09 and 10 also use the stated denominators. For example, 19 fewer recoveries is 0.726% of the 2,617 reference recoveries and 0.511 percentage points of the 3,721 grid entries. This checks arithmetic on the historical counts. [Saved measurements](../results/phase-0.3/documentation-snapshot.json) · [Graph analyses](phase-0.3-graphs.md)

A hand-written trace exposes a target-reference error in the reporting code. For angles of 2°, 1°, 1° and a target of 1°, the tracking errors are 1°, 0°, 0°. The trace reaches the target without crossing it and stays within the 0.5° band through the last sample. Calling `metrics()` returns `settled=False` and `overshoot=-1°` because both calculations use the angle relative to zero. All six saved runs command 0°. [Metric definitions](../../sim/pitch_1dof.py)

| Assertion | What a pass establishes | What remains open |
|---|---|---|
| A3 | The final angle sample falls within the stated tolerance. | Time spent inside the band. |
| C2 | The underlying fitter flags a short trace with too few peaks. | The wrapper converts that failure to negative infinity, so downstream sign checks can treat a missing measurement as decay. |
| D3 | Three fitted growth rates are positive and agree within tolerance. | The assertion omits a clipping check over the fitted interval. |
| D4c–d | The late amplitude envelope has a near-zero fitted slope, and the estimated period is close to a whole number of controller ticks. | Whether the full state repeats. |
| D5 | Two runs have different amplitudes in the measured window. | Whether those amplitudes persist on distinct attracting orbits. |
| D6b | The reported products of amplitude and squared frequency agree within tolerance in two windows. | Long-time convergence. |

These readings follow the predicates in the [regression harness](../../sim/test_regression.py) and the failed-fit handling in the [analysis wrapper](../../sim/servo_lag.py).

## Core work before calling the phase complete

1. **Linear-onset measurement:** replace the older 0.1° test input with verified unclipped data. At wn=120 that input initially requests about 10.45°, exceeding the 5° clamp. Verify the entire fitted interval, not only the starting sample.
2. **Invalid fits:** propagate unknown/failed status explicitly. `servo_lag.envelope_growth()` currently converts failed fits to negative infinity, which can be interpreted as stable. Audit onset bisection and hysteresis for noise-floor effects.
3. **Time and metrics:** reconcile command/state timestamps, include initial-state departure checks, align near-rail shading with the 99% metric, and report “not settled within the window” when appropriate. Preserve controller application timing and Phase 0.2 behavior.
4. **Timing configuration:** record effective controller periods and handle non-integer step ratios explicitly. The simulator currently rounds ratios. Baseline/windup use h=.5 ms; envelope runs use h=1 ms.
5. **Convergence:** hold physical parameters, initial state, gains and h fixed while refining only plant dt. Compare unclipped growth to log(abs(lambda))/h from the sampled matrix, and compare practical response metrics. Choose tolerances before accepting agreement. The dt≤tau/10 guard is not a convergence result.
6. **Retained evidence:** reproduce the core envelope and affected sweeps with tracked per-experiment summaries. The ignored `out/limit_cycle.json` merges section results, but partial/stale cached sections are still not publication provenance without configuration and revision metadata.
7. **Figures:** regenerate affected core figures or explicitly retire their interpretations. The current graph-analysis page warns about old labels; those warnings are not repairs to the generators.

## Scope of the theory

The cubic applies to unsaturated continuous PD. PID adds the integral state and a fourth-order characteristic polynomial. A sampled matrix must match the actual state, controller and hold convention. Linear local stability is not a guarantee of recovery from a large clipped disturbance.

The roughly 18 rad/s criterion is a chosen continuous pole-separation threshold. It is not a universal maximum operating speed. Retaining the existing wn=6, zeta=.7 baseline is a comparison recommendation, not new hardware gain qualification.

## Nonlinear extensions

Amplitude scaling, possible multiple orbits and sampling dependence remain useful documented observations. They do not require a complete bifurcation study before moving to the next modeling phase, provided they remain explicitly provisional. To promote an attracting-orbit claim, test full-state recurrence, response to perturbations and fixed-controller plant-step convergence. A flat fitted envelope or near-integer period alone is insufficient.

## Completion versus publication

Documentation can be reviewed and committed while these issues remain visible. Keep a PR claiming **completed Phase 0.3** in draft until the core items are resolved. A deliberately labelled work-in-progress research snapshot must retain this status rather than imply validated flight-control software.

Before a merge, review the actual diff, run the relevant checks, inspect rendered Markdown/images, and record what was tested. No commit, push, PR creation or merge was performed by this documentation pass.

## Documentation checks

The follow-up pass verified 256 relative Markdown file/image/section links with no unresolved targets and confirmed 18 individual graph sections. `git diff --check` passed. Three unavailable pasted-image references in the original learning notes are explicitly labelled as missing historical attachments rather than rendered as broken embeds. Their image contents were not reconstructed. These checks establish documentation consistency, not simulation convergence.
