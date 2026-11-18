# Phase 0.3 validation

This is the closeout record for Phase 0.3 (servo lag and sampled control). It is
written in the order the work was done: audit first (§0, written **before** any
code changed), then fixes, test changes, the convergence study, the
reproductions and the close-out. Older checklists are in
[analysis/phase-0.3-validation.md](analysis/phase-0.3-validation.md) (history).

---

## §0 Audit (written before changing anything; source revision `d0f19fd` + uncommitted docs)

### 0.1 Metric and reporting functions: exact current definitions

**Logging convention inside `pitch_1dof.simulate()`** (this underlies every metric).
Loop index `i = 0 … n-1`, `n = int(t_end/dt)` (truncating; for `dt = 1/38400 s` and
`t_end = 3, 6, 200, 400 s` the float ratio is `…99999` and one step is dropped).
Per step: controller (if `i % decim == 0`) reads the state at `t_i = i·dt`, then the
servo is advanced to `t_{i+1}`, then the plant is advanced to `t_{i+1}` using the
*end-of-step* servo value. Logged: `t[i] = i·dt` but `theta[i]`, `omega[i]`,
`delta_servo[i]`, `delta_act[i]`, `i_term[i]` are **post-step values at
`t_{i+1}`**; `delta_cmd[i]`, `delta_clamped[i]` are the command **held over
`[t_i, t_{i+1})`**. The initial state at `t=0` is **not logged**. So state arrays
are stamped one `dt` early. `decim = max(1, round(dt_ctrl/dt))` and `dt_ctrl` is
silently snapped to `decim·dt` (no error for a non-integer ratio).

| Function | File | Exact current definition |
|---|---|---|
| `metrics()` `peak_cmd` | `pitch_1dof.py` | `max |delta_cmd|` in deg over logged steps |
| `metrics()` `peak_theta` | `pitch_1dof.py` | `max |theta|` in deg, **relative to 0, initial state excluded** (baseline reports 9.99991 < θ₀=10) |
| `metrics()` `clip_frac` | `pitch_1dof.py` | mean over plant steps of `|delta_cmd_deg| > limit_deg + 1e-9` |
| `metrics()` `t_first_clip` | `pitch_1dof.py` | `t[argmax(clipped)]` (interval-start stamp) or `None` |
| `metrics()` `clip_time` | `pitch_1dof.py` | `count(clipped) · scn.dt` |
| `metrics()` `rail_time` | `pitch_1dof.py` | `count(|delta_act_deg| ≥ 0.99·limit_deg) · scn.dt` |
| `metrics()` `overshoot` | `pitch_1dof.py` | `−s · min(s·theta_deg)`, `s = sign(theta0_deg) or 1`. **Relative to 0, ignores `theta_cmd`**, absolute degrees, signed (negative when θ never crosses 0, e.g. −0.0017° for conditional AW) |
| `metrics()` `t_settle` | `pitch_1dof.py` | `t[last index with |theta_deg| > 0.5]`, else 0.0. **Relative to 0**, measured from t=0, and it is the *interval-start stamp of the last outside sample*: the true first-permanently-inside time is 1–2 `dt` later. Returned even when not settled |
| `metrics()` `settled` | `pitch_1dof.py` | no sample outside the band, or the last outside sample is not the final sample (i.e. the final sample is inside) |
| `summarize()` | `pitch_1dof.py` | prints the above; prints "settled (|theta|<0.5) by t_settle" even if `settled` is False |
| `classify()` | `recoverable_envelope.py` | FAIL if `max |theta| > 45°` (initial state excluded); FAIL unless last `int(0.3/dt)` samples all `< 2°`; `t_recover = t[last |theta| ≥ 2°] + dt` (the `+dt` compensates the early stamp); RECOVERED iff `t_recover ≤ 2.5 s`. Relative to 0 (all envelope runs command 0) |
| `prony_zeta()` | `servo_lag.py` | least-squares linear prediction of order 2/3 + constant on all samples after `skip_s`; ζ of the least-damped complex root; **returns bare float, NaN if no complex root; no status, no conditioning check** |
| `envelope_growth()` | `servo_lag.py` | `envelope_fit(...).sigma` if `ok` else **`-inf`** — a failed fit reads as "decaying" |
| `_linear_onset()` | `servo_lag.py` | θ₀=0.1° (clips at high wn), first sign change of `envelope_growth` over t≥0, linear interpolation. `-inf` counts as stable |
| `_unsettled()` | `servo_lag.py` | `max |theta_deg|` over `t > 0.8T` exceeds 0.5°; relative to 0 |
| `task2_wn_sweep()` | `servo_lag.py` | overshoot/`t_settle` from `metrics()` (`t_end` if not settled); "sustained" = `envelope_growth(t>7 s) > −0.05` |
| `task3_windup()` shading | `servo_lag.py` | shaded "at rail" where `|delta_act_deg| ≥ 5.0 − 1e-6` — **a different threshold from the 0.99·limit metric in the same legend** |
| `envelope_fit()` | `lc_tools.py` | window `[t_lo, t_hi]`, subtract median-midpoint DC, parabolic-refined extrema, drop `|a| ≤ 1e-13·max`, LS fit of `ln|a|` vs t. Failure → NaN + `reason` (`ok` property). No check on `sigma_se`/finite values or on whether the sign of σ is resolved |
| `log_decrement()` | `lc_tools.py` | same-sign peaks, δ over widest span, ζ = δ/√(4π²+δ²); failure → NaN + `reason` |
| `osc_frequency()` | `lc_tools.py` | ω from mean same-sign peak spacing and from Hann-FFT peak; `reason` only if both fail |
| `peak_amplitude()` | `lc_tools.py` | mean/std of `|refined extrema|` about DC; failure → `(nan, nan, 0)`, **no status** |
| `thd()` | `lc_tools.py` | LS harmonic fit; NaN on failure, no status |
| `bisect_onset()` / `bisect_predicate()` | `lc_tools.py` | bisection; NaN on non-finite / `None` (these already propagate unknowns) |
| `fit_through_origin()` / `fit_loglog()` | `lc_tools.py` | LS fits; `fit_loglog` NaN if < 3 points; `fit_through_origin` no guard |
| `sampled_closed_loop()` / `sampled_boundary()` | `lc_tools.py` | exact ZOH of `[θ, ω, δ_servo]` with u held over Tc, u from the state at the start of the period (no compute delay); bisection on spectral radius = 1 |
| `measure()` | `limit_cycle.py` | envelope/frequency/amplitude + `clip_frac` = `|delta_cmd| > lim + 1e-12` (rad) over the window |
| `_lin_run()` / `_unstable_lin()` | `limit_cycle.py` | first clamp hit `|delta_cmd| > lim` (no tolerance); fit window ends 0.02 s before it; fallback magnitude test when σ is NaN |
| `_amp_row()` | `limit_cycle.py` | `clip` = `|delta_cmd| > lim` over window; "settled" = `|A2/A1 − 1| < 0.02` |
| `phase03_snapshot.main()` | `phase03_snapshot.py` | stores `metrics()` and `prony_zeta()` for 6+6 runs to the tracked JSON |

Timestamps are therefore inconsistent: state metrics are stamped one `dt` early,
command metrics are stamped correctly, `classify()` compensates with `+dt`,
`metrics()` does not, and the initial state is invisible to every metric.
Metrics are read at **plant substeps** everywhere (no function reads controller
instants).

### 0.2 Phase 0.3 tests (`sim/test_regression.py`, 26 checks)

R = regression (golden value), V = validation (independent prediction).

| Test | Kind | What it actually asserts | Name claims more? |
|---|---|---|---|
| A1 baseline never saturates (cmd==act) | R | `np.allclose(delta_cmd, delta_act)` with τ=0 (tolerant compare) | Slightly: allclose ≠ "never"; no clamp counter |
| A2 baseline peak cmd == 2.6133 | R | `|peak − 2.6133| < 1e-3` | No |
| A3 baseline settles to ~0 | R | final sample `|θ| < 1e-3°` | **Yes**: one sample, not settling |
| A4 envelope (10,0) RECOVERED | R | `classify()` true | No |
| B1 τ=0 both orderings identical | R | `array_equal` of θ, δ_act, i_term for 3 scenarios | No |
| B2 dt≤τ/10 guard raises | R | `ValueError` raised | No |
| B3 delta_servo0_deg=0 bit-identical to default | R | default vs explicitly passing the default | Tautological; comment says "old behaviour", which it does not check |
| C1 ×3 envelope_fit recovers σ | V | analytic signal, `|σ−σ₀| < 1e-4` and R²>0.999 | No |
| C2 envelope_fit refuses on too few peaks | V | `.ok` is False | No — but nothing tests that callers don't turn the failure into "stable" (`envelope_growth` does) |
| C3 log_decrement recovers ζ=0.1 | V | analytic decay | No |
| C4 osc_frequency recovers 19.5 rad/s | V | analytic sine | No |
| C5/C6 sampled_boundary closed forms | V | τ=0 boundary = 4ζ/h, 1/(ζh) | No |
| D1 onset at nominal 1 kHz == 116.29 | R | `sampled_boundary()` golden — pure linear algebra, **no simulation** | **Yes**: "onset" reads as a measured sim onset |
| D2 wn=110: θ₀=30° decays, σ<0 | R | `σ < −0.5` and late amplitude < 1e-6° | No fit-status assert (NaN would fail, but implicitly) |
| D3 wn=120: σ>0, θ₀-independent while unsaturated | V-ish | three σ > 0 and spread < 1e-4 | **Yes**: "unsaturated" never asserted (probe: max\|cmd\|/lim = 0.0026/0.026/0.26, 0 clip steps — true but unchecked); no fit-status assert |
| D4a limit cycle amplitude == 0.396511 | R | late-window mean peak golden | **Yes**: "limit cycle" (attracting isolated orbit) not established |
| D4b limit cycle frequency == 44.2478 | R | mean peak spacing golden | **Yes** ("limit cycle") |
| D4c limit cycle is periodic | R | `|σ| < 1e-8` over 150–200 s | **Yes**: flat envelope ≠ full-state periodicity |
| D4d orbit period is integer # ticks | R | mean peak spacing/Tc within 1e-3 of integer | **Yes**: "orbit period" |
| D5 settle on DIFFERENT orbits | R | late amplitudes differ > 1e-3° | **Yes**: "settle", "orbits" |
| D6a amplitude still growing at 300 s | R | A2/A1 > 1.3 | Mild ("no settled A") |
| D6b A·ω² converges to ~14.8 | R | two windows agree within 2%, near 14.8 | **Yes**: "converges" from two windows |
| D7 A/δ_max constant < 5% | R | spread < 5% | No |

Regression and validation checks are mixed in one list; nothing distinguishes them.
No test exercises `metrics()` with a nonzero target. No test checks that a
failed fit cannot be classified stable. No "linear" test asserts the clamp count.

### 0.3 Saturation / clip thresholds defined or hard-coded

| Location | Literal / rule |
|---|---|
| `pitch_1dof.Scenario.gimbal_limit_deg` | `5.0` (default) |
| `pitch_1dof.simulate` | `np.clip(delta_raw, ±lim)`; `saturated = delta_raw != delta_clamped` (the exact clamp flag; **not logged**) |
| `pitch_1dof.metrics` | clipped: `> lim_deg + 1e-9`; railed: `≥ 0.99·lim_deg` |
| `pitch_1dof.plot_saturation/plot_windup` | `_mark_limit(ax, 5.0)`, text "+/-5 deg" |
| `servo_lag.task3_windup` | shading `≥ 5.0 − 1e-6` deg; `fill_between(-5, 5)`; `axhline(±5.0)` |
| `recoverable_envelope.BASE` | `gimbal_limit_deg=5.0`; overlay `np.deg2rad(5.0)` |
| `limit_cycle.DMAX_DEG` | `5.0` |
| `limit_cycle.measure` | `> lim + 1e-12` (rad) |
| `limit_cycle._lin_run/_unstable_lin/_amp_row/unsz` | `> lim` (no tolerance) |
| `limit_cycle` "deep saturation" | `clip_frac > 0.99`, `N_DEEP = 0.20` (analysis cut-offs, not clamp limits) |
| `test_regression._run` | `dmax=5.0`; `k*np.deg2rad(5.0)` in D6b detail |
| `phase03_snapshot` | caveat text "0.99 * gimbal_limit" |

Four different clip tests (`>lim`, `>lim+1e-12 rad`, `>lim_deg+1e-9 deg`, exact `!=`)
and two rail tests (`0.99·lim`, `5−1e-6`) exist.

### 0.4 Saved results / figures that depend on functions to be changed

| Artefact | Depends on |
|---|---|
| `results/phase-0.3/documentation-snapshot.json` (tracked) | `metrics()` (overshoot, t_settle, settled, peak_theta, t_first_clip), `prony_zeta()`, timestamps |
| `figures/0.3-baseline-lag.png` | `metrics()` overshoot/t_settle in legend |
| `figures/0.3-wn-sweep.png` | `metrics()` overshoot/t_settle, `envelope_growth()` (−inf) |
| `figures/0.3-onset-window.png` | `_linear_onset()` (clipped input, −inf), `_unsettled()` |
| `figures/0.3-windup-lag.png` | `metrics()` clip/rail time, shading threshold |
| `figures/0.3-zeta-sweep.png` | `prony_zeta()` |
| `figures/0.3-envelope-lag.png`, `0.3-envelope-fast.png` | `classify()`, timestamps |
| `figures/0.3-onset-vs-invtaueff.png`, `0.3-sigma-vs-theta0.png` | `limit_cycle.measure/_unstable_lin`, clip tests, timestamps |
| nonlinear figures (`lc-traces`, `amp-*`, `ridge-and-p3refit`, `lag-corrected-amplitude`, `mode-locking`) | window masks on `h["t"]` (one-`dt` shift), `peak_amplitude()` |
| `out/limit_cycle.json` (ignored) | all of `limit_cycle.py` |
| README, `decisions/servo-lag.md`, `analysis/phase-0.3-graphs.md` numbers | all of the above |
| Phase 0.2 figures (`0.2-*`) | `classify()`/plots — Phase 0.2 artefacts, not regenerated here |

### 0.5 Claims to check rather than accept

- "Saved zero-target runs aren't invalidated by the nonzero-target bug" (Codex). To be checked by re-running the saved configurations with the old and new metric code.
- "Sim (Richardson-extrapolated) matches the exact sampled boundary" (`limit_cycle.s2`). Only an onset location was compared, at one plant step pair, with a fixed controller per arm. The growth *rate* was never compared to `ln max|z| / Tc`.
- "O(dt) stabilising integrator bias: +2.92 % at 208 µs" (docstring). To be measured.

---

## §1 Measurement and reporting fixes

Dynamics are unchanged. The six saved snapshot runs, re-run with old and new code, give
bit-identical θ trajectories. No gain, controller period, plant parameter or model
structure was changed. All changes below are logging, metric, fit and test code, plus
the plant step chosen in §3.

| # | Defect (from §0) | Fix | Where |
|---|---|---|---|
| F1 | Metrics relative to θ = 0, not the target | `metrics()` / `error_metrics()` use e = θ − θ_ref | `pitch_1dof.py` |
| F2 | Overshoot signed, absolute only, negative when no crossing | `overshoot` ≥ 0 (degrees past target, opposite side to e0); `overshoot_frac` = overshoot/\|e0\| | `pitch_1dof.py` |
| F3 | State history stamped one dt early; IC not logged | `h["t"][i] = (i+1)·dt` for states, `h["t_cmd"][i] = i·dt` for commands, `h["x0"]` holds the IC | `simulate()` |
| F4 | `t_settle` = stamp of the last outside sample, from t = 0, returned even when unsettled | last exit from the band, linearly interpolated, measured from `t_event`; `None` with `settled=False` if outside at the end | `error_metrics()` |
| F5 | Mixed sampling (substeps everywhere, `classify` with a `+dt` patch) | **One convention: controller sample instants t_k = k·Tc**, IC included (`controller_samples()`); durations = ticks × Tc. Chosen because the exact sampled prediction is defined there, and because fitting the oversampled substep stream was shown to be ill-conditioned (Prony cond ≈ 4e11, converging to ζ = 0.9221 instead of the exact 0.9243) | `pitch_1dof.py`, `recoverable_envelope.classify`, `limit_cycle.run` |
| F6 | Failed fit → `-inf` → "stable" (`envelope_growth`); `prony_zeta`, `peak_amplitude` had no status | every decay/period/amplitude fit has `.status ∈ {OK, INDETERMINATE}`; `growth_class()` returns GROWING / DECAYING / MARGINAL / INDETERMINATE and **only DECAYING counts as stable**; `envelope_growth` returns the fit itself; Prony flags rank deficiency and cond > 1e11 | `lc_tools.py`, `servo_lag.py`, `limit_cycle.s3` |
| F7 | Four different clip tests, two rail tests | `GIMBAL_LIMIT_DEG`, `RAIL_FRACTION` in `pitch_1dof`; clamp activity is the exact logged flag `h["clamp_active"]` (the same comparison the anti-windup uses) with `clamp_tick_count()`; windup shading uses the metric's 0.99 rule | all modules |
| F8 | `dt_ctrl/dt` silently snapped; `int(t_end/dt)` dropped a step for dt = 1/38400 s | non-integer ratio raises `ValueError`; step count rounds when within 1e-9 | `simulate()` |
| F9 | Controller period silently followed the plant step (`dt_ctrl=0`) in baseline, zeta, windup and envelope runs | every Phase 0.3 run states its controller period (`H_FAST = 0.5 ms`, `H_LOOP = 1 ms`, the historical values) | `servo_lag.py` |
| F10 | `0.3-wncrit-vs-invtau` title quoted a hard-coded "measured slope 1.44" | removed; figure labelled an analytic identity | `servo_analysis.py` |

**Definitions now in force** (also in `pitch_1dof.METRIC_CONVENTION`):

- *Overshoot, step response* (start at rest, θ_ref ≠ 0): overshoot past θ_ref divided by the **step size** \|e0\| = \|θ_ref − θ₀\|.
- *Overshoot, zero-target run* (IC or disturbance, θ_ref = 0): divided by the **initial offset** \|e0\| = \|θ₀\|. One formula covers both. A pure-rate disturbance with e0 = 0 has overshoot `None`.
- *Settling*: band \|e\| ≤ 0.5° by default, or a fraction of \|e0\| (the convergence study uses 2 %). Timed from `t_event`; every current scenario applies its IC, command and bias at t = 0.
- *Sampling*: every metric and fit is read at controller instants.

**Zero-target claim** (Codex: "saved zero-target runs aren't invalidated by the nonzero-target bug").
Checked by re-running all six saved snapshot configurations with the frozen old code and
the new code. All six command θ_ref = 0 and give bit-identical θ trajectories. Because
dt = h in these runs, substeps and controller instants coincide.

| Run (τ) | overshoot old → new (°) | t_settle old → new (s) | peak θ old → new (°) |
|---|---|---|---|
| baseline (0) | +0.456971 → 0.456971 | 0.4825 → 0.48307 | 9.99991 → 10.00000 |
| baseline (10.6 ms) | +0.462036 → 0.462036 | 0.4705 → 0.47128 | 10.00000 → 10.00000 |
| windup-conditional (0) | **−0.001745 → 0** | 1.6940 → 1.69497 | 29.99992 → 30.00000 |
| windup-conditional (10.6 ms) | **−0.001850 → 0** | 1.7340 → 1.73468 | 30.01201 → 30.01201 |
| windup-none (0) | +2.417239 → 2.417239 | 1.4025 → 1.40332 | 29.99992 → 30.00000 |
| windup-none (10.6 ms) | +2.860386 → 2.860386 | 1.4670 → 1.46780 | 30.01201 → 30.01201 |

Verdict: **the claim is literally true and still misleading.** The target bug itself
changes nothing in these runs, because e = −θ when θ_ref = 0. But the same saved numbers
carry three other reporting defects:
- every `t_settle` was 0.6–1.0 ms early (timestamp bug plus last-outside labelling);
- the two non-crossing runs reported a *negative* overshoot;
- `peak_theta` omitted the IC.

No conclusion depended on these at the size observed. Clip and rail times were unaffected.
Test M2 shows the target bug is real for a nonzero target: a 0 → 10° step and a 10 → 0°
IC now give identical metrics.

---

## §2 Tests now match their claims

`sim/test_regression.py` has 38 checks, each labelled `[R]` (18 regression pins) or `[V]`
(20 validation checks against an independent prediction).

| Before | After | Change |
|---|---|---|
| A1 "never saturates (cmd==act)" via `allclose` | A1 clip ticks == 0 (exact flag) | strengthened |
| A3 "settles to ~0" (one sample) | A3 enters the 0.5° band, stays to the end, final \|e\| < 1e-3° | strengthened |
| B3 "bit-identical to the default" (comment said "old behaviour") | B3 "…(guards the default value only)" | renamed; tautology acknowledged |
| — | B4 non-integer `dt_ctrl/dt` raises; B5 timestamp/IC convention | new [V] |
| — | M1 hand trace (2,1,1° vs target 1°); M2 step ≡ mirrored IC; M3 no-crossing overshoot = 0; M4 unsettled → `None` | new [V] |
| C2 fitter refuses too few peaks | C2, plus **C7 a failed fit is never counted as stable** (status and class INDETERMINATE, σ not −inf); C8 control (a good decaying fit *is* DECAYING); C9 bisection propagates failure; C10 amplitude/Prony report INDETERMINATE | new [V]; enforces "no failed fit counted stable" |
| D1 "onset at nominal 1 kHz == 116.29" | D1 "exact sampled-data boundary (linear algebra, no simulation)" | renamed |
| — | **V1** sim's own boundary converges to the exact one (Richardson Tc/16, Tc/32 within 0.1 %); **V2** growth rate 1 % outside the boundary, Richardson within 0.1 % of ln max\|z\|/Tc | new [V] |
| D2 σ < −0.5 | D2 fit status OK **and** DECAYING, before the value check | strengthened |
| D3 "σ > 0 … while unsaturated" | D3 "unclipped (clip ticks == 0): fits OK, GROWING…"; detail notes integrator bias | strengthened (clip counter, status) |
| D4a/b "limit cycle amplitude / frequency" | "[provisional] late-window mean peak amplitude / oscillation frequency" | renamed |
| D4c "limit cycle is periodic" | "[provisional] late-window envelope slope: fit OK, \|σ\| < 1e-6" | renamed, status asserted |
| D4d "orbit period is an integer # of ticks" | "[provisional] mean peak spacing within 0.01 of an integer # of ticks" | renamed |
| D5 "settle on DIFFERENT orbits" | "[provisional] late-window amplitudes differ for θ₀ = 0.002 vs 1°" | renamed |
| D6a/b "still growing" / "A·ω² converges" | "[provisional] grows > 30 % between windows" / "A·ω² agrees within 2 % across those two windows" | renamed, status asserted |
| D7 | "[provisional] late-window A/δ_max spread < 5 %" | renamed |

Re-pinned after moving the fits to controller samples:

| Pin | Measured value | Tolerance |
|---|---|---|
| D4a | 0.396511° (unchanged to 6 digits) | 1e-5 → 1e-4 |
| D4b | 44.2478 rad/s (unchanged) | 1e-3 → 1e-2 |
| D4c | −1.45e-10 (unchanged) | threshold 1e-8 → 1e-6 |
| D4d | 142.0000 ticks | 1e-3 → 1e-2 |

Tolerances were loosened only so the pins stop depending on sampling detail. No
measured value moved.

---

## §3 Convergence study (`sim/phase03_convergence.py`)

**Setup.**
- Gains from pole placement (ζ = 0.7), τ = 10.6 ms.
- Controller Tc = 1 ms with a ZOH. Measurement and command happen at the same instant with no compute delay, exactly as `simulate()` does.
- **Only the plant step varies: dt = Tc/N, N = 1, 2, 4, 8, 16, 32.**
- Every run asserts that the realised decimation equals N and that the clamp never activated (clip ticks = 0).

**Independent prediction.** The exact ZOH discretisation of [θ, ω, δ_servo] with u held
over Tc: Φ = e^{A·Tc} − (∫₀^Tc e^{As}ds·B)·K. From it come the trajectory Φᵏx₀ at the
controller instants, the per-sample growth max\|eig Φ\|, and σ = ln max\|z\|/Tc.

The matrix exponential was checked against a hand-derived closed form, agreeing to
8.3e-13 relative. My first version of that check used an eigendecomposition, which is
wrong here because A has a Jordan block (θ̇ = ω, ω̇ = kδ); it was replaced. The
small-angle approximation sin δ ≈ δ holds because \|δ\| < 3e-3°.

**Tolerances, registered in the script header before the run.**
- **T1:** observed order on the finest three levels lies in [0.85, 1.15]. Theory is 1, since semi-implicit Euler is first order.
- **T2:** the Richardson value R = 2m(Tc/32) − m(Tc/16) is within 0.1 % of exact (2 % for the time-domain envelope fit).
- **T3:** predicted and simulated stable/unstable classes agree on both sides of the boundary, at the finest dt and for R.
- **Production dt:** the largest level with every raw error ≤ 0.5 %.

**(a) Baseline wn = 6, θ₀ = 0.01°.**

| Metric | exact | Tc/1 | Tc/4 | Tc/16 | Tc/32 | order (finest) | \|R − exact\| |
|---|---|---|---|---|---|---|---|
| overshoot / \|e0\| | 0.0465512 | 0.0458745 (−1.45 %) | 0.0463808 | 0.0465085 | 0.0465298 (−0.046 %) | 1.000 | 8e-8 rel |
| 2 % settling time (s) | 0.958973 | 0.959559 | 0.959127 | 0.959012 | 0.958993 (+0.002 %) | 0.993 | 5e-8 rel |
| σ = ln max\|z\|/Tc (1/s) | −4.410446 | −4.411155 | −4.410605 | −4.410484 | −4.410465 | 1.020 | 4e-8 rel |
| max \|θ_sim − θ_exact\|(t_k)/θ₀ | 0 | 1.9e-3 | 4.8e-4 | 1.2e-4 | 6.0e-5 | 0.999 | — |

**(b) ±1 % about the exact boundary 116.2915 rad/s.** θ₀ = 1e-5°, 12 s; max \|cmd\| ≤ 1.6e-3 of the limit, so the clamp never activates.

| σ (1/s) | exact | Tc/1 | Tc/2 | Tc/4 | Tc/8 | Tc/16 | Tc/32 | order | Richardson |
|---|---|---|---|---|---|---|---|---|---|
| inside (wn 115.13), sim map | −0.32395 | −5.304 | −2.784 | −1.546 | −0.933 | −0.628 | −0.476 | 1.003 | −0.32371 (0.07 %) |
| inside, envelope fit | | −5.304 | −2.784 | −1.546 | −0.933 | −0.628 | −0.476 | 1.003 | −0.32371 (0.07 %) |
| outside (wn 117.45), sim map | **+0.32339** | **−4.766** | **−2.190** | **−0.925** | **−0.299** | +0.0128 | +0.1682 | 1.003 | +0.32364 (0.08 %) |
| outside, envelope class | GROWING | DECAYING | DECAYING | DECAYING | DECAYING | GROWING | GROWING | 1.004 | +0.32364 (0.08 %) |

All fits had status OK. The two independent measurements agree to 5 digits: the
time-domain envelope fit, and the eigenvalues of the sim's own one-period map (identified
from three basis runs of length Tc).

**Sim's own stability boundary** (bisection on the identified map):

| Plant step | Tc/1 | Tc/2 | Tc/4 | Tc/8 | Tc/16 | Tc/32 |
|---|---|---|---|---|---|---|
| Boundary (rad/s) | 138.506 | 126.101 | 120.934 | 118.553 | 117.408 | **116.846** |
| Error vs exact | +19.1 % | +8.4 % | +4.0 % | +1.9 % | +0.96 % | +0.48 % |

Observed orders run from 1.26 down to 1.03 at the finest levels. Richardson gives
116.2846, −0.006 % from the exact boundary.

**Results.**
1. **Self-convergence: PASS.** Every metric converges at observed order 0.99–1.03 on the finest levels, matching the theoretical first order.
2. **Correct limit: PASS.** Every Richardson value matches the exact sampled model within 0.08 %, and the stable/unstable classification agrees on both sides at the finest dt and in the limit. The simulator and the analysis therefore describe the same model, including the same delay and lag handling: **no model mismatch.**
3. **The bias has a sign, and it is the dangerous one.** Coarse plant steps add numerical damping, so the sim is always too optimistic.
   - At dt = Tc it calls the loop stable up to 138.5 rad/s, 19 % past where the real sampled loop goes unstable.
   - At dt = 0.5 ms (the old wn-sweep setting) the sim's boundary is 126.10. That **coincides by accident with the τ + h/2 "prediction" of 126.13**, which is why the old "measured onset tracks τ + h/2" story looked confirmed.
   - The likely mechanism: each plant substep uses the end-of-step servo value and then the updated ω, a phase lead of order dt. This is consistent with the measured first-order behaviour but was not isolated in a separate experiment.
4. **Production dt = Tc/32 = 31.25 µs.** It is the largest level with every raw error ≤ 0.5 % (baseline metrics ≤ 0.05 %, boundary location +0.48 %), and it divides both 1 ms and 0.5 ms. **Limit of that tolerance:** 1 % from the boundary the raw growth rate is still 47 % off at this dt. Near-boundary rates and boundary locations are therefore quoted from Richardson or from the exact model, never from one raw run.

Saved: [results/phase-0.3/convergence.json](results/phase-0.3/convergence.json) holds the config, tolerances, every value and the source revision.

![Convergence study: (a) baseline metrics converge at first order; (b) near-boundary growth rates and classification; (c) the sim's own stability boundary versus dt](figures/0.3-convergence.png)

---

## §4 Reproduced headline comparisons

Every run uses production dt = 31.25 µs and the controller period it originally ran
at. Each experiment's full configuration (Scenario fields, both time steps, windows,
rules), its results, the environment and the git revision are saved together:

- [documentation-snapshot.json](results/phase-0.3/documentation-snapshot.json) — `python sim/phase03_snapshot.py`
- [convergence.json](results/phase-0.3/convergence.json)
- [onset-vs-control-period.json](results/phase-0.3/onset-vs-control-period.json)

All three record source revision `cda5b31` with `sim/` unmodified. The simulation is
deterministic, so no seeds are involved. Figures regenerated: see the
[figure register](build-log/phase-0.3-figure-register.md).

### Before / after table (every number that changed)

"Before" = the values quoted in the docs and figures at `d0f19fd`. "After" = this close-out.

| Quantity | Before | After | Why it moved |
|---|---|---|---|
| Baseline overshoot, no lag / lag (wn = 6, θ₀ = 10°, h = 0.5 ms) | 0.456971° / 0.462036° | 0.459761° / 0.465212° | dt 0.5 ms → 31.25 µs (h held) |
| Relative overshoot change from lag | +1.11 % | +1.19 % | same |
| Baseline settling (0.5° band), no lag / lag | 0.4825 / 0.4705 s | 0.4828 / 0.4708 s | timestamp + interpolation fix, dt |
| Baseline `peak_theta` | 9.99991° | 10.00000° | IC now included |
| Prony ζ with lag at design ζ = 0.5 / 0.7 / 0.9 | 0.4823 / 0.6991 / 0.9245 | 0.4812 / 0.6983 / 0.9243 | controller-sample Prony, dt |
| Prony ζ without lag | 0.5004 / 0.7007 / 0.9012 | 0.4997 / 0.7000 / 0.9005 | same |
| Lag effect at ζ = 0.7 | "null" | **slight erosion (−0.0017)** | old +0.0008 Prony bias hid it |
| Windup, conditional AW: clamp time no-lag → lag | 111.5 → 133 ms | 112.0 → 133.5 ms | dt; durations in ticks |
| Windup, conditional AW: near-rail time | 114 → 91.5 ms | 114.0 → 92.0 ms | same |
| Windup, no AW: clamp time | 152.5 → 180.5 ms | 152.5 → 181.5 ms | same |
| Windup, no AW: near-rail time | 154.5 → 139 ms | 154.5 → 139.5 ms | same |
| Windup, no AW: overshoot | 2.417° → 2.860° | 2.427° → 2.883° | same |
| Windup, conditional AW: overshoot | −0.0017° / −0.0018° | 0 / 0 | non-crossing now reports 0 |
| Linear onset, "measured", h = 1 ms | 128.6 rad/s (servo-lag.md) | **116.29** (Richardson 116.2898; exact 116.2915) | old run was integrator-biased + clipped 0.1° IC |
| Linear onset, h = 2 ms | 116.4 | **104.40** (exact 104.4016) | same |
| Linear onset, h = 0.5 ms | — | 123.57 (exact 123.5755) | new |
| Ratio of sampled vs lumped-delay reduction, h = 1 ms | "2.7×" (analytic only) | **2.653×** analytic, **2.653×** sim (Richardson); 2.56× raw at h/32 | now reproduced in simulation |
| Same ratio at h = 0.5 / 2 ms | — | 2.79× / 2.43× | new: the "2.7×" is h-dependent |
| s2 nominal arm "1 ms" onset | (ran at 0.98958 ms, mislabelled) | 116.302 at a true 1 ms (exact 116.292) | non-integer dt_ctrl/dt now raises |
| Apparent 10° onset vs window (10 / 20 / 80 s) | 112 / 121 / 129 | **108 / 116 / 124** (5 s: 100, 40 s: 121) | dt; see conclusion change C2 |
| wn sweep: first "sustained tail" | "~114" (−inf fits counted decayed) | 122 (determinate fits only); not settled from 112; GROWING from 128 | dt, fit status |
| `0.3-wncrit-vs-invtau` "measured slope" | 1.44 (+2.8 %) | removed (never computed) | hard-coded title |
| D3 pin context (σ at wn = 120) | "+0.009, linear growth" | +0.009 is integrator-biased; exact +1.029 s⁻¹ | sim boundary at dt = 0.2 ms is 119.97 |
| Envelope wn = 6, recovered no lag → lag | 2617 → 2598 (−0.7 %) | 2616 → 2597 (−0.73 %) | dt 1 ms → 31.25 µs (h = 1 ms held) |
| Envelope wn = 40 | 2617 → 2330 (−11.0 %) | 2616 → **2219 (−15.2 %)** | same |

Unchanged:
- continuous boundary 132.0755;
- exact sampled boundary 116.2915 and ringing 121.1798;
- lumped estimate 126.1261;
- peak commands (2.6133°);
- s2 fit slopes 1.238 / 1.338;
- every [R] pin D2–D7.

### Conclusions whose wording or direction changed

- **C1, the ζ = 0.7 baseline.** It is a slight *erosion* (ζ_eff 0.6983, overshoot +1.19 %), not a "null". The crossover mechanism is unchanged and agrees with exact roots. Direction: from "no effect" to "small negative effect".
- **C2, "every sub-boundary IC decays; the apparent onset climbs toward wn_crit = 132".** Withdrawn. The settling-band onset climbs **past** the exact boundary 116.29, reaching 124 at 80 s. Above the boundary the clamp bounds the oscillation inside the 0.5° band: at wn = 120 a 10° IC is "settled" at 28.6 s while the clamp is active on ≈70 % of ticks. **New rule:** an attitude settling band cannot certify stability. Use unclipped growth rates or the exact sampled model, and report actuator activity.
- **C3, "the linear onset tracks 2ζ/(τ + h/2)".** Withdrawn. That agreement was plant-integrator bias: dt = 0.5 ms moves the sim's boundary to 126.10, next to the lumped 126.13. The simulator, once converged, reproduces the exact sampled boundary.
- **C4, coarse simulation is optimistic.** New, safety-relevant: with a 1 kHz controller, a 1 ms plant step overstates the stable gain range by 19 %.
- **C5, the lag cost at aggressive gains was understated.** At wn = 40 the recoverable envelope loses **15.2 %** with lag, not 11.0 %. At wn = 6 it is unchanged at 0.7 %. Same direction, larger magnitude: the coarse 1 ms plant step had flattered the lagged loop (see C4).
- **C6, nonlinear orbit claims.** Relabelled PROVISIONAL ([limit-cycles](decisions/limit-cycles.md)). In addition, s3–s8 ran where the sim's own boundary was 118.1–120.0 rad/s, and three s5 control-rate arms were mislabelled.
- Cosmetic: the right-panel title of `0.3-onset-window.png` is clipped at the figure edge. It is left as is, because fixing it means re-running the 80 s windows.

---

## §5 Close-out

**Acceptance criteria**

- [x] Every metric function documented, target-relative, with consistent timestamps: §0, §1, `METRIC_CONVENTION`; tests B5, M1–M4.
- [x] No failed fit can be counted as stable, enforced by a test: `growth_class`, C7 (+ C8–C10).
- [x] Every "linear" test asserts zero clamp activation: D3, V1/V2 (map runs), convergence runs (asserted per run), `task_onset_linear` confirmation runs.
- [x] No test name overclaims: §2 table.
- [x] Self-convergence shown for the baseline and the near-boundary cases: §3, observed order 0.99–1.03.
- [x] Converged results match the exact sampled-data prediction within the stated tolerance (≤ 0.08 % vs 0.1 %), with classification agreeing on both sides: §3 T2/T3, tests V1/V2.
- [x] Headline results reproduced, with configs and hashes saved: §4.
- [x] Nonlinear orbit claims labelled provisional: [limit-cycles](decisions/limit-cycles.md), note 12, graphs 11–18, D4–D7 names.
- [x] Full test suite green: 38/38 (18 R, 20 V), `python sim/test_regression.py`.

**Unresolved (not Phase 0.3 gates)**
- Nonlinear-orbit questions: recurrence, attraction, and convergence of amplitude and period with dt.
- The mechanism of the integrator's stabilising bias. It is consistent with an order-dt phase lead but was not isolated.
- Envelope and windup experiments are PID; the PD sampled analysis does not certify them.
- The ~18 rad/s pole-separation criterion is a design choice, not a measured limit.

**Documents updated:**
- [handoff](build-log/phase-0.3-handoff.md) (regenerated)
- [servo-lag decision](decisions/servo-lag.md)
- [limit-cycles decision](decisions/limit-cycles.md) (new)
- [graph analyses](analysis/phase-0.3-graphs.md)
- [figure register](build-log/phase-0.3-figure-register.md)
- [Phases](Phases.md)
- [index](learning-log/phase-0.3-index.md)
- learning notes 12, 18, 19, 21, 22, 25 and 26 (dated banners)
- README
- `CLAUDE.md` / `AGENTS.md` (new simulation-evidence rules)
