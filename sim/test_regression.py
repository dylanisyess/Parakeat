"""
Test harness for Phases 0.2/0.3 -- runs every load-bearing assertion with NO
plotting, so a savefig error can never again shadow them (it did once: the 0.2
baseline asserts lived after a plot call that crashed on a missing figures/
folder).

Two kinds of check, kept apart on purpose (Phase 0.3 validation):
  REGRESSION  [R]  golden values: "the code still gives the same answer".
                   A pass says nothing about whether the answer is right.
  VALIDATION  [V]  checks against an INDEPENDENT prediction (analytic signal,
                   closed form, exact sampled-data model, symmetry).
Rules enforced here:
  * a test whose name says "linear"/"unclipped" asserts the exact firmware-clamp
    tick counter is 0;
  * a test about stability asserts the fit SUCCEEDED before asserting anything
    about its value (a failed fit is INDETERMINATE, never "stable");
  * names claim no more than the assertion checks. Nonlinear-orbit pins (D4-D7)
    are PROVISIONAL regression pins, not evidence of attracting limit cycles.
All fits read the controller sample instants (pitch_1dof.controller_samples).

Run:  python sim/test_regression.py     (exit 0 = all green, 1 = a failure)
"""

import sys
import dataclasses
import numpy as np

import pitch_1dof as P
from pitch_1dof import (Scenario, simulate, metrics, error_metrics, controller_samples,
                        clamp_tick_count, BASELINE_PD_10, k, GIMBAL_LIMIT_DEG)
from recoverable_envelope import BASE as ENV_BASE, classify
from lc_tools import (envelope_fit, log_decrement, osc_frequency, peak_amplitude,
                      sampled_boundary, sampled_closed_loop, bisect_onset, growth_class,
                      OK, INDETERMINATE, DECAYING, GROWING)
from servo_lag import envelope_growth, prony_zeta

TAU = 0.0106
ZETA = 0.7
TC = 0.001


def _check(results, kind, name, ok, detail=""):
    results.append((kind, bool(ok)))
    print(f"  [{'PASS' if ok else 'FAIL'}] [{kind}] {name}  {detail}")


def _run(wn, theta0_deg, t_end, dt=0.0002, dt_ctrl=TC, tau=TAU, dmax=GIMBAL_LIMIT_DEG):
    """PD-only run (Ki = 0) -- the clamp is the only nonlinearity."""
    return simulate(Scenario(
        name="reg", theta0_deg=theta0_deg, wn=wn, zeta=ZETA, Ki=0.0,
        antiwindup="none", gimbal_limit_deg=dmax, tau_servo=tau,
        t_end=t_end, dt=dt, dt_ctrl=dt_ctrl))


def _tk(h, key="theta"):
    return controller_samples(h, key)


def _map(wn, N, eps_deg=1e-6):
    """The sim's own one-controller-period map, identified from 3 basis runs."""
    M = np.zeros((3, 3))
    for j, ic in enumerate(((eps_deg, 0, 0), (0, eps_deg, 0), (0, 0, eps_deg))):
        h = simulate(Scenario(name="id", theta0_deg=ic[0], omega0_deg=ic[1],
                              delta_servo0_deg=ic[2], wn=wn, zeta=ZETA, Ki=0.0,
                              tau_servo=TAU, dt=TC / N, dt_ctrl=TC, t_end=TC))
        M[:, j] = [h["theta"][-1], h["omega"][-1], h["delta_servo"][-1]]
    return M / np.deg2rad(eps_deg)


def _sim_boundary(N, lo=110.0, hi=130.0, iters=40):
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        if np.abs(np.linalg.eigvals(_map(mid, N))).max() < 1.0:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def main():
    res = []
    print("=== Phase 0.2 baseline (servo disabled, tau_servo=0) ===")
    h = simulate(BASELINE_PD_10)
    m = metrics(BASELINE_PD_10, h)
    _check(res, "R", "A1 baseline: firmware clamp never active (clip ticks == 0)",
           clamp_tick_count(h) == 0 and m["clip_ticks"] == 0, f"(ticks {m['clip_ticks']})")
    _check(res, "R", "A2 baseline peak cmd == 2.6133 deg",
           abs(m["peak_cmd"] - 2.6133) < 1e-3, f"(measured {m['peak_cmd']:.4f})")
    _, th = _tk(h)
    _check(res, "R", "A3 baseline enters the 0.5 deg band, stays to the end, final |e| < 1e-3 deg",
           m["settled"] and m["t_settle"] is not None and abs(np.rad2deg(th[-1])) < 1e-3,
           f"(t_settle {m['t_settle']:.4f} s, final {np.rad2deg(th[-1]):.2e} deg)")
    scn = dataclasses.replace(ENV_BASE, theta0_deg=10.0, omega0_deg=0.0)
    _check(res, "R", "A4 envelope (theta0=10, omega0=0) classified RECOVERED",
           bool(classify(simulate(scn))))

    print("=== Simulator invariants and timing ===")
    same_all = True
    for base in (BASELINE_PD_10,
                 dataclasses.replace(BASELINE_PD_10, theta0_deg=30.0),
                 dataclasses.replace(BASELINE_PD_10, theta0_deg=30.0, Ki=0.3,
                                     bias_torque=0.2, antiwindup="conditional", t_end=5.0)):
        a = simulate(dataclasses.replace(base, tau_servo=0.0, servo_order="clamp_then_lag"))
        b = simulate(dataclasses.replace(base, tau_servo=0.0, servo_order="lag_then_clamp"))
        same_all &= all(np.array_equal(a[key], b[key]) for key in ("theta", "delta_act", "i_term"))
    _check(res, "R", "B1 tau=0: both servo orderings bit-identical", same_all)
    try:
        simulate(Scenario(name="g", tau_servo=0.005, dt=0.001))
        _check(res, "R", "B2 dt<=tau/10 guard raises", False)
    except ValueError:
        _check(res, "R", "B2 dt<=tau/10 guard raises", True)
    a = simulate(dataclasses.replace(BASELINE_PD_10, tau_servo=TAU, dt=0.0005))
    b = simulate(dataclasses.replace(BASELINE_PD_10, tau_servo=TAU, dt=0.0005, delta_servo0_deg=0.0))
    _check(res, "R", "B3 explicit delta_servo0_deg=0 equals the default (guards the default value only)",
           np.array_equal(a["theta"], b["theta"]))
    try:
        simulate(Scenario(name="g", dt=0.0003, dt_ctrl=0.001, tau_servo=TAU, t_end=0.01))
        _check(res, "V", "B4 non-integer dt_ctrl/dt raises (no silent snapping)", False)
    except ValueError:
        _check(res, "V", "B4 non-integer dt_ctrl/dt raises (no silent snapping)", True)
    hh = simulate(Scenario(name="ts", theta0_deg=3.0, wn=6.0, tau_servo=TAU, dt=TC / 4,
                           dt_ctrl=TC, t_end=0.01))
    tk, thk = _tk(hh)
    ok = (hh["t"][0] == TC / 4 and hh["t_cmd"][0] == 0.0 and thk[0] == np.deg2rad(3.0)
          and tk[1] == TC and thk[1] == hh["theta"][3] and hh["meta"]["decim"] == 4)
    _check(res, "V", "B5 timestamps: state[i] at (i+1)dt, cmd[i] at i*dt, k=0 sample is the IC", ok)

    print("=== Metric definitions (target-relative) ===")
    e = error_metrics(np.array([0.0, 1.0, 2.0]), np.array([2.0, 1.0, 1.0]) - 1.0)
    _check(res, "V", "M1 hand trace 2,1,1 deg with target 1: settled, overshoot 0",
           e["settled"] and e["overshoot"] == 0.0 and e["t_settle"] == 0.5, f"({e})")
    common = dict(wn=6.0, zeta=ZETA, Ki=0.0, tau_servo=TAU, dt=TC / 8, dt_ctrl=TC, t_end=3.0)
    s_step = Scenario(name="step", theta0_deg=0.0, theta_cmd_deg=10.0, **common)
    s_ic = Scenario(name="ic", theta0_deg=10.0, theta_cmd_deg=0.0, **common)
    ms, mi = metrics(s_step, simulate(s_step)), metrics(s_ic, simulate(s_ic))
    _check(res, "V", "M2 step 0->10 deg and IC 10->0 deg give the same metrics (e-dynamics identical)",
           abs(ms["overshoot_frac"] - mi["overshoot_frac"]) < 1e-9
           and abs(ms["t_settle"] - mi["t_settle"]) < 1e-9 and ms["clip_ticks"] == 0,
           f"(overshoot {100*ms['overshoot_frac']:.4f}% vs {100*mi['overshoot_frac']:.4f}%, "
           f"t_settle {ms['t_settle']:.5f} vs {mi['t_settle']:.5f} s)")
    e = error_metrics(np.arange(5.0), np.array([3.0, 2.0, 1.0, 0.5, 0.2]))
    _check(res, "V", "M3 a response that never crosses the target reports overshoot 0 (not negative)",
           e["overshoot"] == 0.0)
    e = error_metrics(np.arange(4.0), np.array([3.0, -2.0, 1.5, -1.0]))
    _check(res, "V", "M4 outside the band at the last sample -> not settled, t_settle None",
           (not e["settled"]) and e["t_settle"] is None)

    print("=== Fit tooling (lc_tools) ===")
    t = np.arange(0, 6, 0.0005)
    for sig in (-2.0, 0.0, 1.5):
        y = 0.37 + 3.0 * np.exp(sig * t) * np.sin(120 * t + 0.4)
        f = envelope_fit(t, y, t_lo=0.2)
        _check(res, "V", f"C1 envelope_fit recovers sigma = {sig:+.1f} through a DC offset",
               f.status == OK and (abs(f.sigma - sig) < 1e-4 and f.r2 > 0.999 if sig != 0
                                   else abs(f.sigma) < 1e-6), f"(got {f.sigma:+.6f})")
    ts = np.arange(0, 0.05, 0.0005)
    f = envelope_fit(ts, np.sin(120 * ts))
    _check(res, "V", "C2 envelope_fit on too few peaks: status INDETERMINATE",
           (not f.ok) and f.status == INDETERMINATE)
    g = envelope_growth(ts, np.sin(120 * ts), 0.0)
    _check(res, "V", "C7 a failed fit is never counted as stable (growth_class INDETERMINATE, sigma not -inf)",
           g.status == INDETERMINATE and growth_class(g) == INDETERMINATE
           and growth_class(g) != DECAYING and not (np.isfinite(g.sigma) or g.sigma == -np.inf),
           f"(class {growth_class(g)}, sigma {g.sigma})")
    fd = envelope_fit(t, np.exp(-2 * t) * np.sin(120 * t), t_lo=0.2)
    _check(res, "V", "C8 control: a successful decaying fit IS classified DECAYING",
           growth_class(fd) == DECAYING)
    on, _ = bisect_onset(lambda w: np.nan if w > 0 else -1.0, -1.0, 1.0)
    _check(res, "V", "C9 onset bisection propagates a failed fit as NaN (not a boundary)",
           np.isnan(on))
    pa = peak_amplitude(ts[:6], np.sin(120 * ts[:6]))
    pz = prony_zeta(np.arange(0, 0.01, 0.001), np.zeros(10), order=2)
    _check(res, "V", "C10 amplitude and Prony fits report INDETERMINATE instead of a number",
           pa.status == INDETERMINATE and pz.status == INDETERMINATE)
    wn_t, z_t = 50.0, 0.1
    tt = np.arange(0, 8, 0.0002)
    yy = np.exp(-z_t * wn_t * tt) * np.cos(wn_t * np.sqrt(1 - z_t ** 2) * tt)
    ld = log_decrement(tt, yy)
    _check(res, "V", "C3 log_decrement recovers zeta = 0.100",
           ld.status == OK and abs(ld.zeta - z_t) < 1e-4, f"(got {ld.zeta:.6f})")
    fq = osc_frequency(tt, 2.0 * np.sin(19.5 * tt) + 0.3)
    _check(res, "V", "C4 osc_frequency recovers w = 19.5 rad/s",
           fq.status == OK and abs(fq.w_peak - 19.5) < 1e-3 and abs(fq.w_fft - 19.5) < 0.02,
           f"(peak {fq.w_peak:.5f}, fft {fq.w_fft:.4f})")
    b04, _ = sampled_boundary(0.4, 1 / 600.0, 0.0, k)
    b07, _ = sampled_boundary(0.7, 1 / 600.0, 0.0, k)
    _check(res, "V", "C5 sampled_boundary(tau=0, zeta=0.4) == 4*zeta/h (closed form)",
           abs(b04 - 4 * 0.4 * 600) < 1e-3, f"(got {b04:.4f})")
    _check(res, "V", "C6 sampled_boundary(tau=0, zeta=0.7) == 1/(zeta*h) (closed form)",
           abs(b07 - 600 / 0.7) < 1e-3, f"(got {b07:.4f})")

    print("=== Sampled-data boundary: simulator vs exact (validation) ===")
    bnd, _ = sampled_boundary(ZETA, TC, TAU, k)
    _check(res, "R", "D1 exact sampled-data boundary (linear algebra, no simulation) == 116.2915",
           abs(bnd - 116.2915) < 1e-3, f"(got {bnd:.4f})")
    b16, b32 = _sim_boundary(16), _sim_boundary(32)
    rich = 2 * b32 - b16
    _check(res, "V", "V1 sim's own boundary converges to the exact one: Richardson(Tc/16,Tc/32) within 0.1 %",
           abs(rich - bnd) / bnd < 1e-3 and b16 > b32 > bnd,
           f"(Tc/16 {b16:.3f}, Tc/32 {b32:.3f}, Richardson {rich:.3f}, exact {bnd:.3f})")
    w_out = 1.01 * bnd
    s_ex = np.log(np.abs(np.linalg.eigvals(sampled_closed_loop(w_out, ZETA, TC, TAU, k))).max()) / TC
    s16, s32 = (np.log(np.abs(np.linalg.eigvals(_map(w_out, N))).max()) / TC for N in (16, 32))
    _check(res, "V", "V2 growth rate 1 % outside the boundary: Richardson within 0.1 % of ln max|z|/Tc",
           abs((2 * s32 - s16) - s_ex) / abs(s_ex) < 1e-3,
           f"(Tc/16 {s16:+.4f}, Tc/32 {s32:+.4f}, Richardson {2*s32-s16:+.5f}, exact {s_ex:+.5f} 1/s)")

    print("=== Nonlinear scenarios (PD, Ki=0; clamp is the only nonlinearity) ===")
    h = _run(110.0, 30.0, 40.0)
    tk, thk = _tk(h)
    f = envelope_fit(tk, thk, 1.0)
    A_end = peak_amplitude(tk, thk, 36.0)
    _check(res, "R", "D2 wn=110, theta0=30 deg: fit OK and DECAYING, late amplitude < 1e-6 deg",
           f.status == OK and growth_class(f) == DECAYING and f.sigma < -0.5
           and A_end.status == OK and np.rad2deg(A_end.mean) < 1e-6,
           f"(sigma {f.sigma:+.4f}, A_end {np.rad2deg(A_end.mean):.2e} deg)")

    fits, ticks = [], []
    for th0 in (1e-4, 1e-3, 1e-2):
        hh = _run(120.0, th0, 20.0)
        ticks.append(clamp_tick_count(hh))
        fits.append(envelope_fit(*_tk(hh), 1.0))
    sg = [x.sigma for x in fits]
    _check(res, "R", "D3 wn=120, unclipped (clip ticks == 0): fits OK, GROWING, sigma theta0-independent",
           all(c == 0 for c in ticks) and all(x.status == OK and growth_class(x) == GROWING for x in fits)
           and (max(sg) - min(sg)) < 1e-4,
           f"(clip ticks {ticks}, sigmas {[f'{x:+.5f}' for x in sg]}; at dt=0.2 ms these are "
           f"integrator-biased, see phase03_convergence.py)")

    # D4-D7: PROVISIONAL nonlinear-orbit pins (regression only). They pin what
    # the late-window measurements read; they do NOT establish full-state
    # recurrence, isolation or attraction of an orbit.
    h = _run(125.0, 1.0, 200.0, dt=0.0001)
    tk, thk = _tk(h)
    A = peak_amplitude(tk, thk, 150.0, 200.0)
    fq = osc_frequency(tk, thk, 150.0, 200.0)
    fe = envelope_fit(tk, thk, 150.0, 200.0)
    _check(res, "R", "D4a [provisional] wn=125 late-window mean peak amplitude == 0.39651 deg",
           A.status == OK and abs(np.rad2deg(A.mean) - 0.39651) < 1e-4, f"(got {np.rad2deg(A.mean):.6f})")
    _check(res, "R", "D4b [provisional] wn=125 late-window oscillation frequency == 44.248 rad/s",
           fq.status == OK and abs(fq.w_peak - 44.248) < 1e-2, f"(got {fq.w_peak:.5f})")
    _check(res, "R", "D4c [provisional] wn=125 late-window envelope slope: fit OK, |sigma| < 1e-6",
           fe.status == OK and abs(fe.sigma) < 1e-6, f"(sigma {fe.sigma:+.2e})")
    nt = (2 * np.pi / fq.w_peak) / TC
    _check(res, "R", "D4d [provisional] wn=125 mean peak spacing within 0.01 of an integer # of ticks",
           abs(nt - round(nt)) < 1e-2, f"(T/Tc = {nt:.4f})")

    amps = []
    for th0 in (0.002, 1.0):
        hh = _run(125.0, th0, 200.0, dt=0.0001)
        aa = peak_amplitude(*_tk(hh), 150.0, 200.0)
        amps.append(float(np.rad2deg(aa.mean)) if aa.status == OK else np.nan)
    _check(res, "R", "D5 [provisional] wn=125: late-window amplitudes differ for theta0=0.002 vs 1 deg",
           np.all(np.isfinite(amps)) and abs(amps[0] - amps[1]) > 1e-3,
           f"(A = {amps[0]:.6f} vs {amps[1]:.6f} deg)")

    h = _run(140.0, 1.0, 300.0, dt=0.0001)
    tk, thk = _tk(h)
    A1, A2 = peak_amplitude(tk, thk, 100.0, 200.0), peak_amplitude(tk, thk, 200.0, 300.0)
    f1, f2 = osc_frequency(tk, thk, 100.0, 200.0), osc_frequency(tk, thk, 200.0, 300.0)
    okf = all(x.status == OK for x in (A1, A2, f1, f2))
    r1, r2 = A1.mean * f1.w_peak ** 2, A2.mean * f2.w_peak ** 2
    _check(res, "R", "D6a [provisional] wn=140: mean amplitude grows > 30 % from 100-200 s to 200-300 s",
           okf and A2.mean / A1.mean > 1.3, f"(A {np.rad2deg(A1.mean):.2f} -> {np.rad2deg(A2.mean):.2f} deg)")
    _check(res, "R", "D6b [provisional] wn=140: A*w^2 agrees within 2 % across those two windows, near 14.8",
           okf and abs(r1 - r2) / r2 < 0.02 and abs(r2 - 14.8) < 0.3, f"(A*w^2 {r1:.4f} -> {r2:.4f})")

    A_by_dmax = []
    for dmax in (0.5, 1.0, 2.0):
        hh = _run(125.0, 1.0, 200.0, dt=0.0001, dmax=dmax)
        aa = peak_amplitude(*_tk(hh), 150.0, 200.0)
        A_by_dmax.append(float(np.rad2deg(aa.mean)) / dmax if aa.status == OK else np.nan)
    spread = max(A_by_dmax) / min(A_by_dmax) - 1.0
    _check(res, "R", "D7 [provisional] late-window A/delta_max spread < 5 % for delta_max = 0.5, 1, 2 deg",
           np.all(np.isfinite(A_by_dmax)) and spread < 0.05,
           f"(A/dmax = {[f'{x:.5f}' for x in A_by_dmax]}, spread {100*spread:.2f}%)")

    n_r = sum(1 for kd, _ in res if kd == "R")
    n_v = sum(1 for kd, _ in res if kd == "V")
    fails = [i for i, (_, ok) in enumerate(res) if not ok]
    print(f"----> {len(res)} checks ({n_r} regression, {n_v} validation), "
          f"{len(res)-len(fails)} passed, {len(fails)} failed: "
          f"{'ALL GREEN' if not fails else 'RED (failures above)'}")
    return 0 if not fails else 1


if __name__ == "__main__":
    sys.exit(main())
