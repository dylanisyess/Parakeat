# Phase 0.3 — analysis of every curated figure

This page analyzes all **18** existing Phase 0.3 figures. It complements the concept notes rather than assuming that mentioning a filename is a graph analysis. Each entry states the experiment, observations, explanation and limit of the conclusion.

**Phase 0.3 close-out (2026-11-17):** figures 01, 02, 04–10 were regenerated with the validated tooling (production plant step 31.25 µs, explicit controller period, controller-instant metrics, fit status) — see the callout under each heading and the [validation record](../phase-0.3-validation.md). Figures 11–18 are PROVISIONAL and were not regenerated. The original review text is retained below each callout. **Earlier evidence review: 2026-11-17.** All 18 images were visually inspected against their source functions. The baseline, Prony damping, windup metrics and nominal linear boundary were rerun with [the snapshot generator](../../sim/phase03_snapshot.py); [results and metadata](../results/phase-0.3/documentation-snapshot.json) are retained. Full envelope and nonlinear sweeps were not rerun. Existing images are preserved, including old titles; warnings below precede images with superseded claims.

These are AI-assisted analysis drafts, not a claim that the author personally performed or understood every analysis. The language follows the learning notes, while measurements are attributed to their actual source.

[Validation status](../phase-0.3-validation.md) · [Source register](../build-log/phase-0.3-figure-register.md) · [Concept index](../learning-log/phase-0.3-index.md)

## Reading order

| Question | Figures |
|---|---|
| Why does the baseline barely change? | 01–03 |
| Where do performance and stability limits come from? | 04–07 |
| What happens to clipping and recovery? | 08–10 |
| What can the nonlinear experiments establish? | 11–18 |

## Common conventions

Design ω_n sets gains; measured ω is ringing frequency. They are not interchangeable. τ is servo time constant, h is controller period, and dt is plant integration step. Positive gimbal means positive pitch torque. PD cases use Ki=0; windup and envelope cases use PID. Unless stated otherwise, ζ=.7 and τ=.0106 s in the lag arm.

*(Fixed in the close-out: states are now stamped at the end of their step, the initial state is logged, and all metrics are read at controller sample instants.)* Historically, the logger associated post-step states with interval-start timestamps. The nonlinear plant also retains sin(δ); clipping is not literally its only nonlinearity, though it dominates many small-gimbal experiments.

## 01 baseline-lag

> [!note] Regenerated 2026-11-17 (validation) — supersedes the numbers below
> Controller h = 0.5 ms (unchanged), plant dt = 31.25 µs (was 0.5 ms), metrics at controller instants, target-relative. Overshoot **0.459761° → 0.465212°** (4.598 % → 4.652 % of the 10° offset), a **+1.19 %** relative change (was +1.11 %). Settling (0.5° band, interpolated) 0.4828 s → 0.4708 s. 0 clamp ticks. Conclusion unchanged: a small effect, not exact equality. [Validation §4](../phase-0.3-validation.md)

**Status:** Baseline rerun; image retains historical wording.

**Question and setup.** Does adding the assumed servo lag materially change the slow baseline? The three panels show pitch, commanded/delivered gimbal, and integral contribution versus time. Compare PD at ω_n=6 rad/s, ζ=.7, θ₀=10°, τ=0 versus .0106 s, dt=h=.5 ms, for 3 s. The low-frequency model predicts a small damping change near ζ=1/√2.

**What the graph shows.** The pitch traces nearly overlap. The rerun gives overshoot 0.456971° → 0.462036°, a 0.005065° increase (about 1.11% relative). Both raw commands peak at 2.6133°, below the 5° clamp. The integral contribution stays zero because Ki=0. Delivered gimbal initially trails the requested correction.

**Why it happens.** The actuator visibly lags even though the resulting angle changes little. Delayed P and delayed D both affect the modes; at this design damping their first-order contributions to damping ratio nearly cancel. This is not an anti-windup effect.

**What to conclude.** The image calls this a “null”; read that as a small effect, not exact equality. Its 0.48/0.47 s settling labels use the existing 0.5° band and timestamp convention, not a universal settling-time definition. Keep these gains as the comparison baseline; do not generalize to aggressive gains.

![baseline-lag: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-baseline-lag.png)

Connected concepts: [Note 18](../learning-log/Phase%200.3/Phase%200.3%20No.%2018%20Comparing%20Lag%20and%20No%20Lag.md), [Note 20](../learning-log/Phase%200.3/Phase%200.3%20No.%2020%20Why%20the%20First%20Damping%20Prediction%20Failed.md).

## 02 zeta-sweep

> [!note] Regenerated 2026-11-17 (validation) — supersedes the numbers below
> Prony is now fitted on **controller samples** (the substep fit was ill-conditioned, cond ≈ 4e11, and biased). The figure also shows the exact sampled-model ζ. Lag-arm ζ: **0.4812 / 0.6983 / 0.9243** at design 0.5 / 0.7 / 0.9 (was 0.4823 / 0.6991 / 0.9245). Exact sampled: 0.4811 / 0.6983 / 0.9243. **Wording change:** at ζ = 0.7 the lag *slightly erodes* damping (−0.0017). The earlier "null" verdict came from the +0.0008 Prony bias. The crossover story (erode below 1/√2, improve above) is unchanged. [Validation §4](../phase-0.3-validation.md)

**Status:** Damping measurements rerun; crossover is approximate.

**Question and setup.** At fixed ω_n=6 and τ=.0106, does lag always lower damping? The horizontal axis is design ζ and the vertical axis is fitted modal ζ. The dashed diagonal is the ideal no-lag reference; blue is the continuous cubic calculation; orange points are Prony fits. The source uses a 2° disturbance, 6 s duration and dt=h=.5 ms.

**What the graph shows.** The measurements lie below the diagonal near ζ=.5 (about .482), nearly on it near .7 (about .699), and above it near .9 (about .925). The fitted points closely follow the continuous-root curve at this low speed.

**Why it happens.** The first-order correction is ω_nτ(ζ²−1/2), which changes sign at 1/√2. This explains why the same servo can lower or raise a modal damping ratio depending on the starting design.

**What to conclude.** The vertical line is the low-frequency first-order crossover, not an exact threshold for every ω_nτ. Higher damping ratio alone does not establish better total performance, lower demand, or more robustness. The plot uses Prony, not log decrement.

![zeta-sweep: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-zeta-sweep.png)

Connected concepts: [Note 16](../learning-log/Phase%200.3/Phase%200.3%20No.%2016%20Measuring%20Damping.md), [Note 20](../learning-log/Phase%200.3/Phase%200.3%20No.%2020%20Why%20the%20First%20Damping%20Prediction%20Failed.md).

## 03 zeta-eff-formulas

**Status:** Continuous analytic comparison.

**Question and setup.** How far can the low-frequency damping approximation be trusted? Sweep design ω_n at ζ=.7 and τ=.0106. The black curve comes from continuous cubic roots; orange omits the acceleration-dependent term; blue retains it to first order. No controller sampling or clamp appears in these curves.

**What the graph shows.** At low ω_n the corrected curve is close to the cubic result. Around 40 rad/s, the cubic damping is about .407 while the corrected first-order line remains near .696. The chosen pole-separation condition fails near 18 rad/s; modal damping crosses below .5 near 34 rad/s on the plotted grid.

**Why it happens.** A small first-order correction near the crossover does not make higher-order effects disappear. As servo and attitude time scales approach one another, the two-state approximation loses accuracy.

**What to conclude.** The label “truth” means exact roots of this particular continuous linear model. It does not mean exact hardware or sampled behavior. Use all three modes outside the low-frequency regime; 18 is a stated design criterion, not a universal maximum.

![zeta-eff-formulas: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-zeta-eff-formulas.png)

Connected concepts: [Note 20](../learning-log/Phase%200.3/Phase%200.3%20No.%2020%20Why%20the%20First%20Damping%20Prediction%20Failed.md), [Note 27](../learning-log/Phase%200.3/Phase%200.3%20No.%2027%20Connecting%20Servo%20Lag%20Back%20to%20Gains.md).

## 04 wn-sweep

> [!note] Regenerated 2026-11-17 (validation) — supersedes the image description below
> h = 1 ms, dt = 31.25 µs (was 0.5 ms). The exact sampled boundary 116.29 is now drawn next to the continuous 132.08. Unsettled points are marked "not settled within 10 s", not "never settles". The 10° IC is first **not settled at wn = 112**. The first *determinate* sustained or growing tail (σ > −0.05 over 7–10 s) is at **122**, and the first GROWING class at **128**. These large-IC thresholds sit *above* the linear boundary because the clamp bounds the oscillation (see 06). The two INDETERMINATE fits (wn = 4: too few peaks) are reported, not counted as decayed. [Validation §4](../phase-0.3-validation.md)

**Status:** Historical numerical sweep; boundary/settling interpretation needs repair.

**Question and setup.** What happens when requested loop speed rises at a fixed 10° disturbance? Top: overshoot. Bottom: time associated with entering the 0.5° band. Source: PD, ζ=.7, dt=.5 ms, h=1 ms, 10 s runs, ±5° clamp; compare τ=0 and .0106. Increasing gains can also increase clipping, so faster design poles need not mean a faster nonlinear recovery.

**What the graph shows.** The lag arm develops more overshoot and much longer settling than the no-lag arm. The bottom curve reaches the 10 s plotting cap around the high-gain region. The figure overlays continuous root criteria at approximately 18, 34 and 132 rad/s.

**Why it happens.** The large disturbance combines actuator saturation, servo dynamics and sampling. This is a performance sweep of a discretized nonlinear model, not a measurement of the unclipped linear stability boundary.

**What to conclude.** “Never settles” must read “not settled within this run.” The displayed finite-window onset annotation is not a reliable linear boundary. At h=1 ms the exact sampled boundary is 116.2915, not 132.0755; coarse-step behavior must be checked for convergence. Do not use this image to choose a maximum allowed flight gain.

![wn-sweep: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-wn-sweep.png)

Connected concepts: [Note 17](../learning-log/Phase%200.3/Phase%200.3%20No.%2017%20Finding%20the%20Stability%20Boundary.md), [Note 26](../learning-log/Phase%200.3/Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md), [Note 27](../learning-log/Phase%200.3/Phase%200.3%20No.%2027%20Connecting%20Servo%20Lag%20Back%20to%20Gains.md).

## 05 wncrit-vs-invtau

> [!note] Regenerated 2026-11-17 (validation)
> The hard-coded "time-domain sim measures slope 1.44 (+2.8 %)" title was removed. The figure is now labelled an analytic Routh–Hurwitz identity. The +2.8 % had been plant-integrator bias; see [the convergence study](../phase-0.3-validation.md).

**Status:** Analytic illustration; measured-slope subtitle is unsupported.

**Question and setup.** How does the continuous PD stability condition scale with servo speed? Plot ω_n,crit against 1/τ at fixed ζ=.7. Routh gives ω_n,crit=2ζ/τ, so the expected slope is 1.4.

**What the graph shows.** All points sit on the straight line with slope 1.40. That agreement is built in: the generating function calculates the points from the same formula. The subtitle claims a measured slope of 1.44, but this function supplies no independently measured data for that claim.

**Why it happens.** A faster modeled servo raises the continuous small-signal boundary in inverse proportion to τ. This is useful intuition and an algebraic illustration.

**What to conclude.** Retain the line as an analytic result; withdraw the measured-slope subtitle until independently measured points, timing and uncertainty are retained. A fixed nonzero controller period changes the relevant boundary, so this is not sampled-system validation.

![wncrit-vs-invtau: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-wncrit-vs-invtau.png)

Connected concepts: [Note 19](../learning-log/Phase%200.3/Phase%200.3%20No.%2019%20Scaling%20Is%20Not%20Independent%20Validation.md), [Note 25](../learning-log/Phase%200.3/Phase%200.3%20No.%2025%20Why%20Effective%20Delay%20Was%20Not%20Enough.md).

## 06 onset-window

> [!important] Regenerated 2026-11-17 (validation) — the conclusion below is REVERSED
> h = 1 ms, dt = 31.25 µs (was 0.5 ms, which put the sim's own boundary at 126.1). Apparent 10°-IC onset vs window: **5 s → 100, 10 s → 108, 20 s → 116, 40 s → 121, 80 s → 124 rad/s** (was 112 / 121 / 129 for 10 / 20 / 80 s).
> The curve passes **above** the exact sampled boundary 116.29. The old reading ("climbs toward wn_crit, so every sub-boundary IC decays") is withdrawn.
> Panel A shows why. At wn = 120 (above the boundary) the 10° IC is reported "settled" at 28.6 s, yet it keeps a ≈0.066° oscillation at ≈95 rad/s with the **firmware clamp active on ≈70 % of ticks**. At wn = 112 it converges to ~1e-14°.
> A settling-band test cannot detect that saturated oscillation. Stability must be judged from unclipped growth rates and the exact sampled model, and actuator activity must be checked separately. [Validation §4](../phase-0.3-validation.md)

**Status:** Historical interpretation withdrawn.

**Question and setup.** Can a short observation window mistake a slow transient for a sustained oscillation? Left: recorded responses at ω_n=122 for 2° and 12° disturbances. Right: the old large-step classifier as the window grows from 5 to 80 s. The source uses dt=.5 ms and h=1 ms.

**What the graph shows.** The stored trajectories decay in this discretization; the larger initial response lasts much longer. The apparent threshold rises from roughly 100 to 129 rad/s with longer observation. These are observations of that numerical experiment.

**Why it happens.** A window-dependent classifier is not a mathematical stability boundary. The general lesson about finite observation remains useful, but the original explanation treated integration error and sampling too casually.

**What to conclude.** The title calling 122 “below boundary” is superseded: the exact sampled reference at h=1 ms loses local stability at 116.2915. The old 0.1° linear-onset input can also clip. This figure does not prove that all sub-boundary initial conditions decay or exclude a subcritical branch. Use the next figure and convergence tests for the boundary question.

![onset-window: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-onset-window.png)

Connected concepts: [Note 14](../learning-log/Phase%200.3/Phase%200.3%20No.%2014%20Small%20Disturbances%20vs%20Large%20Disturbances.md), [Note 17](../learning-log/Phase%200.3/Phase%200.3%20No.%2017%20Finding%20the%20Stability%20Boundary.md), [Note 25](../learning-log/Phase%200.3/Phase%200.3%20No.%2025%20Why%20Effective%20Delay%20Was%20Not%20Enough.md).

## 07 onset-vs-invtaueff

> [!note] Re-run 2026-11-17 (validation)
> Re-run with controller-instant sampling, the exact clamp flag, and a fixed nominal arm. The "1 ms" nominal arm previously ran at 0.98958 ms: dt = 1/38400 s was silently snapped to 38 steps. It now gives **116.302 vs exact 116.292 (+0.009 %)**. All lag arms agree with the exact boundary within 0.024 % (Richardson), the clamp is never active in any fit window, and the fit slopes (1.238 / 1.338) are unchanged. Data: [onset-vs-control-period.json](../results/phase-0.3/onset-vs-control-period.json).

**Status:** Sampled-model comparison; historical sweep data need retained provenance.

**Question and setup.** Can τ+h/2 represent the full sample-and-hold effect? The first two panels plot onset against inverse effective time constant for τ+h/2 and τ+h. Orange points include servo lag; blue squares use τ=0. The right panel plots onset times τ_eff: an exact substitution would make it flat at 2ζ=1.4. Source s2 varies controller periods from 1/150 to 1/9600 s with refined plant steps.

**What the graph shows.** The fitted lag-arm slopes shown are 1.238 and 1.338, rather than 1.40. In the residual panel both measured and exact sampled markers bend away from the horizontal prediction. The nominal h=1 ms exact result reruns as 116.2915 rad/s versus 126.1261 from τ+h/2.

**Why it happens.** Because the exact sampled reference has the same systematic discrepancy, the effective-delay substitution itself is insufficient; the difference cannot all be assigned to simulation error.

**What to conclude.** These are two approximate interpretations of timing, not evidence that the implementation secretly waits an extra tick. Preserve the actual command schedule. The full sweep was not rerun here; the nominal matrix result was. Local stability still says nothing by itself about saturated PID recovery.

![onset-vs-invtaueff: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-onset-vs-invtaueff.png)

Connected concepts: [Note 24](../learning-log/Phase%200.3/Phase%200.3%20No.%2024%20Sampling%20Without%20Servo%20Lag.md), [Note 25](../learning-log/Phase%200.3/Phase%200.3%20No.%2025%20Why%20Effective%20Delay%20Was%20Not%20Enough.md), [Note 26](../learning-log/Phase%200.3/Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md).

## 08 windup-lag

> [!note] Regenerated 2026-11-17 (validation) — supersedes the numbers below
> h = 0.5 ms, dt = 31.25 µs, durations = controller ticks × h; the shading now uses the same 0.99·limit rule as the metric. Conditional AW: clamp time **112.0 → 133.5 ms**, near-rail **114.0 → 92.0 ms** (was 111.5 → 133, 114 → 91.5). No AW: clamp 152.5 → 181.5 ms, near-rail 154.5 → 139.5 ms, overshoot **2.427° → 2.883°** (was 2.417 → 2.860). Conditional-AW overshoot is now reported as 0 (the response never crosses), not −0.002°. Directions unchanged. [Validation §4](../phase-0.3-validation.md)

**Status:** Scalar metrics rerun; image shading threshold differs.

**Question and setup.** Does lag increase time in saturation? Three panels show angle, gimbal and integral contribution. Use θ₀=30°, ω_n=6, ζ=.7, Ki=.3, +.2 N·m bias, conditional anti-windup, dt=h=.5 ms and a 5 s run. Default ordering is firmware clamp then servo lag.

**What the graph shows.** The angle responses nearly overlap. The integral term stays flat initially, then changes and approaches approximately −2.55° of gimbal contribution to cancel the bias. Rerun firmware-clamp time increases 111.5→133 ms, while delivered near-rail time decreases 114→91.5 ms. Without anti-windup, the separate rerun overshoot increases 2.417→2.860°.

**Why it happens.** The command can exceed its limit before the lagging servo reaches it. Conditional integration freezes when accumulating error would push further into clipping. Thus command-clamp time and delivered near-rail time can move in opposite directions.

**What to conclude.** The scalar metric defines near-rail as ≥99% of the limit, but the old shading uses an almost-exact rail. Do not read the shaded width as the reported duration. This PID result needs its own validation; continuous PD theory does not cover the integral state.

![windup-lag: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-windup-lag.png)

Connected concepts: [Note 21](../learning-log/Phase%200.3/Phase%200.3%20No.%2021%20Clamp%20Time%20vs%20Near%20Rail%20Time.md), [Note 27](../learning-log/Phase%200.3/Phase%200.3%20No.%2027%20Connecting%20Servo%20Lag%20Back%20to%20Gains.md).

## 09 envelope-lag

> [!note] Regenerated 2026-11-17 (validation) — supersedes the counts below
> PID + conditional AW, wn = 6, h = 1 ms held, dt = 31.25 µs (was 1 ms), classification at controller instants with the IC included. **2616 → 2597 recovered (−0.73 %)**, was 2617 → 2598. Conclusion unchanged. [Validation §4](../phase-0.3-validation.md)

**Status:** Historical grid result; not rerun in this pass.

**Question and setup.** How much recovery coverage is lost at baseline gains? Horizontal axis: initial angle 0–60°. Vertical: initial rate −150 to +150°/s. Colors are lagged recovery/failure; the black contour is the matched no-lag boundary. Source: 61×61 grid, PID Ki=.3, ω_n=6, ζ=.7, dt=h=1 ms, zero initial servo/integral state and zero bias.

**What the graph shows.** The lagged blue region differs from the reference mainly near the upper-right boundary. The stored counts are 2617→2598 recovered points, 19 fewer, or about .73% relative loss. This is about .51 percentage points of the complete 3721-point grid.

**Why it happens.** For positive starting angle, positive angular rate moves away from the target and consumes stopping margin; negative rate initially helps. A short actuator response time costs comparatively little at the slow baseline, though it still removes some boundary points.

**What to conclude.** Recovery is defined over a 3 s run: final .3 s within 2°, recovery by 2.5 s, no recorded angle above 45°. Grid count is not exact continuous area or global reachability. The initial-state logging limitation and grid convergence remain open. The 45° wall is partly definitional, not an actuator law.

![envelope-lag: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-envelope-lag.png)

Connected concepts: [Note 22](../learning-log/Phase%200.3/Phase%200.3%20No.%2022%20What%20the%20Recoverable%20Envelope%20Means.md), [Note 26](../learning-log/Phase%200.3/Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md).

## 10 envelope-fast

> [!important] Regenerated 2026-11-17 (validation) — the magnitude below is superseded
> wn = 40, same settings. **2616 → 2219 recovered (−15.2 %)**, was 2617 → 2330 (−11.0 %). The lag costs about 4 points more of the grid than reported: the coarse 1 ms plant step had flattered the lagged loop. Direction unchanged. [Validation §4](../phase-0.3-validation.md)

**Status:** Historical matched stress comparison; not rerun in this pass.

**Question and setup.** Repeat the envelope experiment at ω_n=40, changing both gains according to the same pole-placement formulas. All other grid/classifier settings match the preceding figure. Within this figure the black contour uses the SAME aggressive gains without servo lag.

**What the graph shows.** The stored count drops 2617→2330: 287 fewer recovered points, about 10.97% relative loss, or 7.71 percentage points of the full grid. Unlike the baseline figure, losses extend along both the positive-rate boundary and the negative-rate side near large initial angles.

**Why it happens.** Aggressive commands reverse while the servo is still responding to earlier commands. Initial motion toward the target does not guarantee recovery: it can carry the rocket past the target before delayed braking takes effect.

**What to conclude.** The result prices lag for this PID, grid and classifier, not for every controller at 40 rad/s. Do not compare this lag arm with a no-lag arm at different gains. The larger loss supports checking nonlinear recovery alongside linear poles; the full grid still needs retained reproduction and convergence evidence.

![envelope-fast: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-envelope-fast.png)

Connected concepts: [Note 18](../learning-log/Phase%200.3/Phase%200.3%20No.%2018%20Comparing%20Lag%20and%20No%20Lag.md), [Note 22](../learning-log/Phase%200.3/Phase%200.3%20No.%2022%20What%20the%20Recoverable%20Envelope%20Means.md), [Note 27](../learning-log/Phase%200.3/Phase%200.3%20No.%2027%20Connecting%20Servo%20Lag%20Back%20to%20Gains.md).

## 11 sigma-vs-theta0

> [!warning] PROVISIONAL (Phase 0.3 close-out, 2026-11-17)
> Not regenerated. This figure was produced at a plant step (0.1–0.2 ms) where the simulator's own linear boundary sits at 118–120 rad/s instead of the exact 116.29, and before the measurement fixes. Orbit, mode-locking and amplitude-law readings are provisional; see [decisions/limit-cycles](../decisions/limit-cycles.md).

**Status:** Exploratory; hysteresis/noise-floor interpretation unresolved.

**Question and setup.** Does measured growth depend on initial angle? Left: envelope slope σ versus θ₀ at design ω_n=110 and 120. Dashed vertical lines mark first detected clipping. Source s3 uses PD, τ=.0106, dt=.2 ms, h=1 ms, 40 s IC runs; the right panel carries state through gain sweeps with 100 s dwell.

**What the graph shows.** At small ICs the 120 curve is slightly positive while the 110 curve is clearly negative. As ICs increase and clipping intervenes, fitted slopes change. The right panel labels different sweep-up/down edges, but much of its output sits near zero.

**Why it happens.** Amplitude-independent growth while unclipped is consistent with local linear dynamics. Large-IC fits include nonlinear transients. Carrying state between runs is necessary for a hysteresis test, but a trace that has decayed into numerical noise cannot provide a meaningful growth estimate.

**What to conclude.** A nearly zero slope alone does not establish a persistent orbit or a bifurcation. Fit validity and the noise floor must be audited before interpreting those apparent hysteresis edges. The plot supports distinguishing small-signal behavior from finite-amplitude response, not a global classification.

![sigma-vs-theta0: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-sigma-vs-theta0.png)

Connected concepts: [Note 14](../learning-log/Phase%200.3/Phase%200.3%20No.%2014%20Small%20Disturbances%20vs%20Large%20Disturbances.md), [Note 17](../learning-log/Phase%200.3/Phase%200.3%20No.%2017%20Finding%20the%20Stability%20Boundary.md), [Note 23](../learning-log/Phase%200.3/Phase%200.3%20No.%2023%20Sampling%20and%20Candidate%20Mode%20Locking.md).

## 12 lc-traces

> [!warning] PROVISIONAL (Phase 0.3 close-out, 2026-11-17)
> Not regenerated. This figure was produced at a plant step (0.1–0.2 ms) where the simulator's own linear boundary sits at 118–120 rad/s instead of the exact 116.29, and before the measurement fixes. Orbit, mode-locking and amplitude-law readings are provisional; see [decisions/limit-cycles](../decisions/limit-cycles.md).

**Status:** Reproducible numerical cases; nonlinear convergence unresolved.

**Question and setup.** What does the candidate periodic response look like? The left column zooms angle, rate, acceleration and gimbal at the end of a 400 s PD run, ω_n=125, τ=.0106, dt=.1 ms, h=1 ms. The right column shows the full trace, late amplitude, IC dependence, and a growing ω_n=140 contrast.

**What the graph shows.** At this discretization the 125 run maintains about .3965° amplitude; its frequency is about 44.2478 rad/s, not the design 125. Acceleration is visibly nonsinusoidal and raw gimbal commands greatly exceed the ±5° delivered limit. Different ICs approach roughly .2945°, .3297° and .3965° in the stored experiments. The 140 contrast grows over the plotted window.

**Why it happens.** The clamp and servo can produce a nearly sinusoidal angle from a much less sinusoidal torque, because rotational integration suppresses higher-frequency components. Different late amplitudes motivate investigating distinct numerical orbits.

**What to conclude.** Fixed-step repeatability does not prove convergence or attraction in the intended continuous plant with sampled control. The 400 s duration is a diagnostic experiment, not a motor burn. Read “never settles” as “still growing in this window.” Large simulated pitch excursions are outside a credible one-axis flight interpretation.

![lc-traces: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-lc-traces.png)

Connected concepts: [Note 13](../learning-log/Phase%200.3/Phase%200.3%20No.%2013%20Describing%20Functions%20and%20Amplitude.md), [Note 15](../learning-log/Phase%200.3/Phase%200.3%20No.%2015%20Growing%20Oscillations.md), [Note 23](../learning-log/Phase%200.3/Phase%200.3%20No.%2023%20Sampling%20and%20Candidate%20Mode%20Locking.md), [Note 26](../learning-log/Phase%200.3/Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md).

## 13 amp-vs-deltamax

> [!warning] PROVISIONAL (Phase 0.3 close-out, 2026-11-17)
> Not regenerated. This figure was produced at a plant step (0.1–0.2 ms) where the simulator's own linear boundary sits at 118–120 rad/s instead of the exact 116.29, and before the measurement fixes. Orbit, mode-locking and amplitude-law readings are provisional; see [decisions/limit-cycles](../decisions/limit-cycles.md).

**Status:** Exploratory scaling; frequency-invariance title overstates result.

**Question and setup.** Does widening the clamp scale the late oscillation amplitude? At ω_n=125, vary δ_max from .5° to 20°. Left: log-log attitude amplitude versus clamp. Right: measured oscillation frequency versus clamp. Source s4 uses PD, dt=.1 ms, h=1 ms, 300 s runs, with late measurements over 225–300 s.

**What the graph shows.** The displayed amplitude exponent is .9319, close to but not exactly the predicted +1. The frequency varies roughly 44–55 rad/s across the plot, despite the title saying it does not move.

**Why it happens.** For a small-angle plant with consistently scaled states and input bounds, homogeneity motivates approximate amplitude scaling with available torque. Here the initial angle is held fixed and different nonlinear orbits can be selected; at 20° the small-gimbal approximation is also less accurate.

**What to conclude.** This supports approximate scaling over these cases, not exact invariance. A full scaling test must scale initial conditions consistently and separate frequency/orbit changes from clamp effects. All nonlinear results remain subject to plant-step convergence.

![amp-vs-deltamax: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-amp-vs-deltamax.png)

Connected concepts: [Note 13](../learning-log/Phase%200.3/Phase%200.3%20No.%2013%20Describing%20Functions%20and%20Amplitude.md), [Note 23](../learning-log/Phase%200.3/Phase%200.3%20No.%2023%20Sampling%20and%20Candidate%20Mode%20Locking.md), [Note 26](../learning-log/Phase%200.3/Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md).

## 14 amp-vs-omega

> [!warning] PROVISIONAL (Phase 0.3 close-out, 2026-11-17)
> Not regenerated. This figure was produced at a plant step (0.1–0.2 ms) where the simulator's own linear boundary sits at 118–120 rad/s instead of the exact 116.29, and before the measurement fixes. Orbit, mode-locking and amplitude-law readings are provisional; see [decisions/limit-cycles](../decisions/limit-cycles.md).

**Status:** Exploratory relation; growing cases are not settled amplitudes.

**Question and setup.** How does amplitude vary with measured ringing frequency when design gains change? Log-log axes show late attitude amplitude versus measured ω with δ_max=5°. Orange points satisfy the source’s window-based settled criterion; red crosses are still growing at 300 s. Timing/windows match s4 above.

**What the graph shows.** The fitted orange exponent is −2.343, steeper than the −2 reference. The growing red cases occupy much larger angles and lower frequencies. The horizontal variable is measured ω, not design ω_n.

**Why it happens.** For a sinusoidal angle, required acceleration amplitude is Aω². Bounded torque motivates A proportional to 1/ω²; finite servo attenuation can steepen the relationship. This motivates the later lag-corrected comparison.

**What to conclude.** Changing design ω_n changes the controller as well as the observed orbit. Correlation does not prove frequency is the sole cause of amplitude. Red markers describe finite-window amplitudes, not equilibria. The source calls a run settled when late/early window amplitudes differ by less than 2%; that alone does not prove an attracting limit cycle.

![amp-vs-omega: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-amp-vs-omega.png)

Connected concepts: [Note 13](../learning-log/Phase%200.3/Phase%200.3%20No.%2013%20Describing%20Functions%20and%20Amplitude.md), [Note 15](../learning-log/Phase%200.3/Phase%200.3%20No.%2015%20Growing%20Oscillations.md).

## 15 amp-collapse

> [!warning] PROVISIONAL (Phase 0.3 close-out, 2026-11-17)
> Not regenerated. This figure was produced at a plant step (0.1–0.2 ms) where the simulator's own linear boundary sits at 118–120 rad/s instead of the exact 116.29, and before the measurement fixes. Orbit, mode-locking and amplitude-law readings are provisional; see [decisions/limit-cycles](../decisions/limit-cycles.md).

**Status:** Historical normalization withdrawn.

**Question and setup.** Can both clamp and gain sweeps collapse onto one normalized amplitude? The orange normalization uses the design-frequency A_sat formula; blue substitutes measured frequency throughout that formula. The horizontal axis enumerates runs, not a continuous physical variable.

**What the graph shows.** Orange ratios spread from order unity to thousands. Blue ratios cluster near the proposed constant around 2.2. That visual compression initially appeared to rescue the prediction.

**Why it happens.** The source’s later retraction is precise: substituting measured ω for design ω_n everywhere also substitutes inside Kp and Kd, although those gains were fixed during each run. Algebraically the blue ratio is just Aω²/α_max multiplied by √(1+4ζ²), so it is not a separate validation of the original normalization.

**What to conclude.** Measured frequency was obtained from the trace, not inferred from amplitude; the mistake is the interpretation of the substituted formula. Retain this plot as a failed-prediction record. Hold gains fixed when deriving the command amplitude A√(Kp²+Kd²ω²), and use the next figure for the direct acceleration ratio.

![amp-collapse: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-amp-collapse.png)

Connected concepts: [Note 13](../learning-log/Phase%200.3/Phase%200.3%20No.%2013%20Describing%20Functions%20and%20Amplitude.md), [Note 19](../learning-log/Phase%200.3/Phase%200.3%20No.%2019%20Scaling%20Is%20Not%20Independent%20Validation.md).

## 16 ridge-and-p3refit

> [!warning] PROVISIONAL (Phase 0.3 close-out, 2026-11-17)
> Not regenerated. This figure was produced at a plant step (0.1–0.2 ms) where the simulator's own linear boundary sits at 118–120 rad/s instead of the exact 116.29, and before the measurement fixes. Orbit, mode-locking and amplitude-law readings are provisional; see [decisions/limit-cycles](../decisions/limit-cycles.md).

**Status:** Exploratory reanalysis with restricted subsets.

**Question and setup.** After withdrawing the normalization, compare Aω²/α_max directly against implied describing-function gain N. Small N indicates deep clipping. The right panel refits amplitude-frequency scaling for selected deeply saturated cases. Source s7 extends the s4-style 300 s runs at dt=.1 ms, h=1 ms.

**What the graph shows.** The left ratio rises toward roughly 1.23 in very deep clipping, below 4/π≈1.273. On the right, the displayed settled subset exponent is −2.168; the growing subset is −2.0071. Different cutoffs are shown: N≤.35 for the settled refit and N≤.2 for the growing subset/reference region.

**Why it happens.** Deep clipping makes the command more square-wave-like, motivating its 4/π fundamental. Restricting a fit changes which approximation is plausible; the remaining deficit motivates adding servo attenuation.

**What to conclude.** Growing runs remain growing even if Aω² has an approximately stable relationship. The N-axis is itself inferred using a describing-function approximation, so it is not an independent physical measurement. Cutoffs and exclusions must be reported, not chosen silently to improve agreement. This is not the sampling-only stability formula.

![ridge-and-p3refit: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-ridge-and-p3refit.png)

Connected concepts: [Note 13](../learning-log/Phase%200.3/Phase%200.3%20No.%2013%20Describing%20Functions%20and%20Amplitude.md), [Note 19](../learning-log/Phase%200.3/Phase%200.3%20No.%2019%20Scaling%20Is%20Not%20Independent%20Validation.md).

## 17 lag-corrected-amplitude

> [!warning] PROVISIONAL (Phase 0.3 close-out, 2026-11-17)
> Not regenerated. This figure was produced at a plant step (0.1–0.2 ms) where the simulator's own linear boundary sits at 118–120 rad/s instead of the exact 116.29, and before the measurement fixes. Orbit, mode-locking and amplitude-law readings are provisional; see [decisions/limit-cycles](../decisions/limit-cycles.md).

**Status:** Exploratory harmonic approximation.

**Question and setup.** Does first-order servo attenuation explain the remaining trend? Define A_hat=A√(1+(ωτ)²) using measured ω. Left: corrected and uncorrected normalized acceleration versus N. Right: A_hat versus ω against the −2 prediction. Source s7r reuses saved s7 results; it does not generate independent runs.

**What the graph shows.** The correction lifts most points toward 4/π and brings the amplitude-frequency points closer to the inverse-square line. Near shallow saturation the corrected ratio still falls below the reference. The growing red crosses remain plotted separately.

**Why it happens.** The servo magnitude response attenuates a sinusoid by 1/√(1+(ωτ)²). Removing that factor is physically motivated and predicts a local uncorrected slope between −2 and −3. Improvement is consistent with that mechanism.

**What to conclude.** This requires a dominant harmonic, sufficiently deep clipping and sufficiently stationary frequency. Peak amplitude is not identical to fundamental amplitude; s7f investigates that distinction and excludes drifting cases from fixed-frequency harmonic fitting. Agreement does not establish existence, uniqueness or convergence of a nonlinear orbit.

![lag-corrected-amplitude: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-lag-corrected-amplitude.png)

Connected concepts: [Note 13](../learning-log/Phase%200.3/Phase%200.3%20No.%2013%20Describing%20Functions%20and%20Amplitude.md), [Note 16](../learning-log/Phase%200.3/Phase%200.3%20No.%2016%20Measuring%20Damping.md), [Note 26](../learning-log/Phase%200.3/Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md).

## 18 mode-locking

> [!warning] PROVISIONAL (Phase 0.3 close-out, 2026-11-17)
> Not regenerated. This figure was produced at a plant step (0.1–0.2 ms) where the simulator's own linear boundary sits at 118–120 rad/s instead of the exact 116.29, and before the measurement fixes. Orbit, mode-locking and amplitude-law readings are provisional; see [decisions/limit-cycles](../decisions/limit-cycles.md).

**Status:** Provisional sampling dependence; locking claim needs stronger tests.

**Question and setup.** Does changing controller period change the orbit? Test A holds ω_n=126 and varies initial angle, showing period in seconds and controller ticks for h=.5 and 1 ms. Test B instead retunes ω_n to 1.03 times each numerical onset and plots distance from an integer tick count. Plant dt=.1 ms; runs last 400 s and are measured over 300–400 s.

**What the graph shows.** At fixed gains, the .5 ms arm is near .051 s while the 1 ms arm has periods roughly .198–.294 s, with one drifting case higher. The right panel includes non-integer tick residuals even for runs labelled locked by their very small fitted envelope slope.

**Why it happens.** Sampling affects the observed nonlinear response. However, constant amplitude and an estimated period ratio are weaker evidence than full-state recurrence at controller ticks. Test B changes gains, so it answers a different question from Test A.

**What to conclude.** The source’s “locked” classifier is based on |σ|<10⁻¹², not direct full-state recurrence or attraction. Do not equate that label with proven phase locking. Resolve plant-step sensitivity at fixed gains/h, and test recurrence of angle, rate and servo state before promoting a locking claim.

![mode-locking: Phase 0.3 experiment, interpreted and qualified in the preceding text](../figures/0.3-mode-locking.png)

Connected concepts: [Note 23](../learning-log/Phase%200.3/Phase%200.3%20No.%2023%20Sampling%20and%20Candidate%20Mode%20Locking.md), [Note 26](../learning-log/Phase%200.3/Phase%200.3%20No.%2026%20Numerical%20Convergence%20vs%20Physical%20Timing.md).

## What these graphs change in the design

The existing slow baseline remains the sensible comparison case, pending focused convergence. Exact continuous roots explain the added mode; the sampled transition matrix gives the appropriate local sampled boundary. Neither replaces a matched nonlinear recovery test. The unresolved orbit questions can remain extensions while core Phase 0.3 validation is finished.

The next modeling phase should add a documented thrust curve and explicitly state which mass properties remain fixed. No graph here establishes hardware readiness or powered-flight state-estimation accuracy.
