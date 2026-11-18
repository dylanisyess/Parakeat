"""
Phase 0.3 -- TIME-DOMAIN experiments on the plant + servo lag.

Companion to servo_analysis.py (which does the linear root analysis). Everything
here drives the one simulate() from pitch_1dof.py with tau_servo on/off and
MEASURES the result -- damping by system-ID, divergence by envelope-growth fit,
never by eyeballing overshoot or a magnitude tripwire.

Signal-chain model is clamp_then_lag (firmware output limit, then servo lag);
see pitch_1dof.py and decisions/servo-lag.md. All runs use the production plant
step dt = 31.25 us chosen by sim/phase03_convergence.py, with the controller
period stated explicitly per experiment (H_FAST = 0.5 ms, H_LOOP = 1 ms). All
metrics and fits read controller sample instants and carry a fit status.

The headline of the phase is the zeta sweep (task_zeta): a first-order lag does
NOT simply "erode damping." It erodes below zeta = 1/sqrt(2) and IMPROVES above
it; our design zeta = 0.7 sits on the crossover, which is why the baseline is a
null result.
"""

import dataclasses
from dataclasses import dataclass
from multiprocessing import Pool
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from pitch_1dof import (Scenario, simulate, metrics, k, controller_samples, clamp_tick_count,
                        rail_mask, PRODUCTION_DT)
from recoverable_envelope import THETA0_DEG, OMEGA0_DEG, BASE as ENV_BASE, classify
from servo_analysis import (effective_modes, zeta_eff_corrected, wn_crit,
                            _quiet_ceilings, ZETA, TAU)
from lc_tools import (envelope_fit, growth_class, sampled_boundary, sampled_closed_loop, peak_amplitude,
                      OK, INDETERMINATE, GROWING, DECAYING, MARGINAL)

REPO_ROOT = Path(__file__).resolve().parent.parent
FIG_DIR = REPO_ROOT / "TVC_Rocket_Notes" / "figures"

# Plant step for every run in this file: the production step chosen by the
# convergence study (sim/phase03_convergence.py): dt = Tc/32 = 31.25 us keeps
# the sim's own linear stability boundary within 0.5 % of the exact sampled one
# and the baseline metrics within 0.05 %. (The pre-validation DT = 0.5 ms put
# the boundary 8.4 % too high at a 1 ms controller.)
DT = PRODUCTION_DT
# Controller periods are now EXPLICIT. Before the validation fix several runs
# passed dt_ctrl = 0 ("controller every plant step"), so the controller period
# silently followed the plant step. Holding these fixed is what lets the plant
# step change without changing the controller (one-variable discipline).
H_FAST = 0.0005     # baseline, zeta sweep, windup: the historical h = dt = 0.5 ms
H_LOOP = 0.001      # wn sweep, onset experiments, envelope: 1 kHz loop

C_NOLAG = "#3D71C9"   # blue  -- tau = 0 reference
C_LAG = "#C96A28"     # orange-- tau = 10.6 ms
C_G = "#4E9A51"       # green
C_LIMIT = "#B23B3B"


# ----------------------------------------------------------------------------
# Measurement helpers (system-ID, not eyeballing)
# ----------------------------------------------------------------------------
@dataclass
class PronyFit:
    zeta: float = np.nan
    cond: float = np.nan          # condition number of the regression matrix
    rank: int = 0
    reason: str = ""

    @property
    def status(self):
        return OK if (self.reason == "" and np.isfinite(self.zeta)) else INDETERMINATE

    def __float__(self):
        return float(self.zeta)


PRONY_COND_MAX = 1e11   # above this the LS problem is ill-conditioned (see below)


def prony_zeta(t, y, order=3, skip_s=0.05):
    """Damping of the dominant mode from a linear-predictive (Prony) fit.

    Fits y[n] = sum a_i y[n-i] + c over all samples after skip_s (to let the
    fast servo mode die), factors the characteristic polynomial, maps discrete
    roots to continuous poles s = ln(z)/dt and returns zeta of the least-damped
    complex pair, as a PronyFit with an explicit status.

    FEED IT CONTROLLER SAMPLES (pitch_1dof.controller_samples). At the
    controller instants the unclipped sampled loop is EXACTLY a linear
    recurrence of the state order, so order 2 (no lag) / 3 (lag) is the right
    model. On the oversampled substep stream it is not, and the regression
    becomes ill-conditioned: at h = 0.5 ms, dt = h/32 the condition number was
    4e11 and the fitted zeta converged to 0.9221 instead of the exact sampled
    0.9243 (Phase 0.3 validation). Hence the PRONY_COND_MAX status check.
    """
    t = np.asarray(t, float)
    dt = t[1] - t[0]
    skip = int(round(skip_s / dt))
    y = np.asarray(y[skip:], float)
    n = len(y)
    if n < 4 * (order + 1):
        return PronyFit(reason="too few samples")
    R = np.empty((n - order, order + 1))
    b = y[order:]
    for i in range(1, order + 1):
        R[:, i - 1] = y[order - i:n - i]
    R[:, -1] = 1.0
    coef, _, rank, sv = np.linalg.lstsq(R, b, rcond=None)
    cond = float(sv.max() / sv.min()) if sv.min() > 0 else np.inf
    if rank < order + 1:
        return PronyFit(cond=cond, rank=int(rank), reason="rank-deficient regression")
    if not np.isfinite(cond) or cond > PRONY_COND_MAX:
        return PronyFit(cond=cond, rank=int(rank), reason=f"ill-conditioned (cond {cond:.1e})")
    roots = np.roots(np.concatenate([[1.0], -coef[:order]])).astype(complex)
    s_ = np.log(roots) / dt
    cpx = s_[np.abs(s_.imag) > 1e-6]
    if len(cpx) == 0:
        return PronyFit(cond=cond, rank=int(rank), reason="no complex pair")
    root = cpx[np.argmax(cpx.real)]          # dominant (least-damped) pair
    return PronyFit(zeta=float(-root.real / np.abs(root)), cond=cond, rank=int(rank))


def envelope_growth(t, y, t_lo):
    """Envelope fit of y after t_lo, returned AS THE FIT (lc_tools.EnvelopeFit).

    Before the Phase 0.3 validation fix this returned sigma, or -inf when the
    fit failed, and every caller then read -inf as "decayed": a missing
    measurement was silently counted as stable. Now the caller gets the fit and
    must look at .status / lc_tools.growth_class(): INDETERMINATE is never a
    stability verdict.
    """
    return envelope_fit(t, y, t_lo=t_lo)


def _pair(base):
    """(no-lag, lag) runs of a Scenario, as (scn, hist, metrics) tuples."""
    out = []
    for tau in (0.0, TAU):
        s = dataclasses.replace(base, tau_servo=tau)
        h = simulate(s)
        out.append((s, h, metrics(s, h)))
    return out


def _cfg(scn):
    """The parts of a Scenario a reader needs to reproduce a run."""
    return dataclasses.asdict(scn)


def _sampled_zeta(wn, zeta, h, tau):
    """zeta of the dominant pair of the EXACT sampled closed loop (s = ln z / h)."""
    ev = np.linalg.eigvals(sampled_closed_loop(wn, zeta, h, tau, k)).astype(complex)
    s_ = np.log(ev) / h
    c = s_[np.abs(s_.imag) > 1e-9]
    r = c[np.argmax(c.real)]
    return float(-r.real / abs(r))


# ===========================================================================
# HEADLINE -- zeta sweep at fixed wn, tau: lag erodes below 1/sqrt2, improves above
# ===========================================================================
def task_zeta():
    wn = 6.0
    zetas_meas = [0.5, 0.7, 0.9]
    print("=== Zeta sweep (HEADLINE): wn=6, tau=10.6 ms, measured by Prony fit ===")
    print(f"  controller h = {H_FAST*1e3:.2f} ms, plant dt = {DT*1e6:.2f} us; Prony on "
          f"controller samples (order 2 no lag / 3 lag)")
    rows = []
    eps = wn * TAU
    print(f"  {'zeta':>5s} {'no-lag meas':>12s} {'lag meas':>9s} {'sampled':>8s} {'cont.':>8s} "
          f"{'formula':>8s} {'effect':>9s}")
    for z in zetas_meas:
        base = Scenario(name="z", theta0_deg=2.0, wn=wn, zeta=z, Ki=0.0,
                        t_end=6.0, dt=DT, dt_ctrl=H_FAST)
        fits = {}
        for tau, order in ((0.0, 2), (TAU, 3)):
            sc = dataclasses.replace(base, tau_servo=tau)
            h = simulate(sc)
            assert clamp_tick_count(h) == 0
            tk, th = controller_samples(h, "theta")
            fits[tau] = prony_zeta(tk, np.rad2deg(th), order=order)
        f0, f1 = fits[0.0], fits[TAU]
        exact_c = effective_modes(wn, z, TAU)[0]
        exact_s = _sampled_zeta(wn, z, H_FAST, TAU)
        form = zeta_eff_corrected(wn, z, TAU)
        if f1.status != OK:
            eff = INDETERMINATE
        else:
            eff = ("erodes" if f1.zeta < z - 1e-3 else ("improves" if f1.zeta > z + 1e-3 else "null"))
        rows.append(dict(zeta=z, scenario=_cfg(base), no_lag=f0.zeta, no_lag_status=f0.status,
                         lag=f1.zeta, lag_status=f1.status, lag_cond=f1.cond,
                         exact_sampled=exact_s, exact_continuous=exact_c, formula=form,
                         effect=eff))
        print(f"  {z:5.2f} {f0.zeta:12.4f} {f1.zeta:9.4f} {exact_s:8.4f} {exact_c:8.4f} "
              f"{form:8.4f} {eff:>9s}   [{f0.status}/{f1.status}]")

    zfine = np.linspace(0.4, 0.94, 200)
    zeff_fine = np.array([effective_modes(wn, z, TAU)[0] for z in zfine])
    good = ~np.isnan(zeff_fine)
    fig, ax = plt.subplots(figsize=(9, 6.5))
    ax.plot([0.4, 0.94], [0.4, 0.94], color="0.5", lw=1.4, ls="--", label="no lag (zeta_eff = zeta)")
    ax.plot(zfine[good], zeff_fine[good], color=C_NOLAG, lw=2.2,
            label="with lag, exact continuous cubic roots")
    ax.plot([r["zeta"] for r in rows], [r["exact_sampled"] for r in rows], "x", color="k",
            ms=9, mew=1.6, zorder=6, label=f"with lag, exact sampled model (h = {H_FAST*1e3:g} ms)")
    ax.plot([r["zeta"] for r in rows], [r["lag"] for r in rows], "o", color=C_LAG, ms=10,
            mec="k", mew=0.8, zorder=5, mfc="none" if any(r["lag_status"] != OK for r in rows) else C_LAG,
            label="with lag, MEASURED (Prony, controller samples)")
    ax.axvline(1 / np.sqrt(2), color=C_G, lw=1.3, ls=":")
    ax.text(1 / np.sqrt(2) + 0.004, 0.44, "crossover\nzeta = 1/sqrt(2)\n= 0.707", color=C_G,
            fontsize=8.5, va="bottom")
    ax.annotate("lag ERODES damping", (0.55, effective_modes(wn, 0.55, TAU)[0]),
                xytext=(0.52, 0.83), fontsize=9, color=C_LAG,
                arrowprops=dict(arrowstyle="->", color=C_LAG))
    ax.annotate("lag IMPROVES damping", (0.87, effective_modes(wn, 0.87, TAU)[0]),
                xytext=(0.60, 0.90), fontsize=9, color=C_NOLAG,
                arrowprops=dict(arrowstyle="->", color=C_NOLAG))
    ax.set_xlabel("Design damping ratio  zeta")
    ax.set_ylabel("Effective damping  zeta_eff  (after servo lag)")
    ax.set_title(f"wn = 6, tau = 10.6 ms: lag erodes damping below zeta = 1/sqrt(2) and\n"
                 f"improves it above (first order in wn*tau = {eps:.3f}); zeta = 0.7 is near the null")
    ax.legend(fontsize=9, loc="lower right")
    ax.grid(alpha=0.3)
    ax.set_xlim(0.4, 0.94)
    ax.set_ylim(0.4, 0.94)
    fig.tight_layout()
    path = FIG_DIR / "0.3-zeta-sweep.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"  saved {path}\n")
    return dict(rows=rows, plant_dt=DT, controller_h=H_FAST)


# ===========================================================================
# TASK 1 -- baseline comparison theta0=10, wn=6, lag vs no-lag
# ===========================================================================
def task1_baseline():
    base = Scenario(name="baseline", theta0_deg=10.0, wn=6.0, zeta=ZETA, Ki=0.0,
                    t_end=3.0, dt=DT, dt_ctrl=H_FAST)
    (s0, h0, m0), (s1, h1, m1) = _pair(base)
    assert m0["clip_ticks"] == 0 and m1["clip_ticks"] == 0
    zeff = effective_modes(6.0, ZETA, TAU)[0]
    print("=== Task 1: baseline theta0=10, wn=6 (lag vs no-lag) ===")
    print(f"  h = {H_FAST*1e3:.2f} ms, dt = {DT*1e6:.2f} us; exact zeta_eff = {zeff:.4f}")
    for lbl, m in [("no-lag", m0), ("lag   ", m1)]:
        print(f"  {lbl}: overshoot {m['overshoot']:.6f} deg ({100*m['overshoot_frac']:.4f} % of 10 deg)"
              f" | settle(0.5 deg) {m['t_settle']:.5f} s | peak cmd {m['peak_cmd']:.4f} deg")
    d_ov = m1["overshoot"] - m0["overshoot"]
    print(f"  overshoot change with lag {d_ov:+.6f} deg ({100*d_ov/m0['overshoot']:+.3f} % relative)\n")

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    for h, m, c, lbl in ((h0, m0, C_NOLAG, "no lag"), (h1, m1, C_LAG, f"lag {TAU*1e3:.1f} ms")):
        tk, th = controller_samples(h, "theta")
        ax1.plot(tk, np.rad2deg(th), color=c, lw=1.8,
                 label=f"{lbl}:  overshoot {m['overshoot']:.3f} deg, settled (0.5 deg) {m['t_settle']:.3f} s")
    ax1.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax1.set_ylabel("Pitch angle  theta  (deg)")
    ax1.set_title(f"Baseline wn=6, h={H_FAST*1e3:g} ms: lag changes overshoot by {100*d_ov/m0['overshoot']:+.2f} % "
                  f"(exact zeta_eff {zeff:.3f} vs design {ZETA})")
    ax1.legend(fontsize=9, loc="upper right")
    ax1.grid(alpha=0.3)
    ax2.plot(*controller_samples(h0, "delta_act"), color=C_NOLAG, lw=1.8, label="no lag: delivered")
    ax2.step(*controller_samples(h1, "delta_cmd"), where="post", color=C_LAG, lw=1.0, ls="--",
             label="lag: commanded (raw, held)")
    ax2.plot(*controller_samples(h1, "delta_act"), color=C_LAG, lw=1.8,
             label="lag: delivered (servo trails by ~tau)")
    for ln in ax2.get_lines():
        ln.set_ydata(np.rad2deg(ln.get_ydata()))
    ax2.relim(); ax2.autoscale_view()
    ax2.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax2.set_ylabel("Gimbal  delta  (deg)")
    ax2.legend(fontsize=9, loc="upper right")
    ax2.grid(alpha=0.3)
    ax3.plot(h0["t"], np.rad2deg(h0["i_term"]), color=C_NOLAG, lw=1.6)
    ax3.plot(h1["t"], np.rad2deg(h1["i_term"]), color=C_LAG, lw=1.6)
    ax3.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax3.set_ylim(-1, 1)
    ax3.text(0.5 * h1["t"][-1], 0.45, "Ki = 0 (pure PD): integrator idle; no clipping (0 clamp ticks).",
             fontsize=9, ha="center", bbox=dict(boxstyle="round", fc="white", ec="0.7"))
    ax3.set_ylabel("Integrator term\n(deg of gimbal)")
    ax3.set_xlabel("Time (s)")
    ax3.grid(alpha=0.3)
    fig.tight_layout()
    path = FIG_DIR / "0.3-baseline-lag.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"  saved {path}\n")
    return dict(scenario=_cfg(base), no_lag=m0, lag=m1, zeta_eff_exact=zeff)


# ===========================================================================
# TASK 2 -- wn sweep: overshoot / settling / envelope-growth vs wn
# ===========================================================================
WN_SWEEP = np.arange(4.0, 150.0, 2.0)
WN_T_END = 10.0
WN_FIT_LO = 7.0


def _wn_job(args):
    tau, wn = args
    s = Scenario(name="s", theta0_deg=10.0, wn=float(wn), zeta=ZETA, Ki=0.0, tau_servo=tau,
                 t_end=WN_T_END, dt=DT, dt_ctrl=H_LOOP)
    h = simulate(s)
    m = metrics(s, h)
    f = envelope_growth(*controller_samples(h, "theta"), WN_FIT_LO)
    return dict(tau=tau, wn=float(wn), overshoot=m["overshoot"], overshoot_frac=m["overshoot_frac"],
                t_settle=m["t_settle"], settled=m["settled"], clip_ticks=m["clip_ticks"],
                sigma=f.sigma, sigma_se=f.sigma_se, fit_status=f.status, growth=growth_class(f),
                fit_reason=f.reason)


def task2_wn_sweep(pool):
    rows = pool.map(_wn_job, [(tau, wn) for tau in (0.0, TAU) for wn in WN_SWEEP])
    R = {tau: [r for r in rows if r["tau"] == tau] for tau in (0.0, TAU)}
    lag = R[TAU]
    # "Sustained tail": a DETERMINATE fit with sigma > -0.05 1/s over t > 7 s.
    # INDETERMINATE fits are listed, never read as decayed.
    sustained = [r["wn"] for r in lag if r["fit_status"] == OK and r["sigma"] > -0.05]
    wn_onset = min(sustained) if sustained else np.nan
    growing = [r["wn"] for r in lag if r["growth"] == GROWING]
    indet = [(r["tau"], r["wn"]) for r in rows if r["fit_status"] != OK]
    not_settled = [r["wn"] for r in lag if not r["settled"]]
    wn_2nd, wn_z50 = _quiet_ceilings()
    b_s, _ = sampled_boundary(ZETA, H_LOOP, TAU, k)
    print("=== Task 2: wn sweep, tau=10.6 ms (theta0=10 deg), h = 1 ms, dt = 31.25 us ===")
    print(f"  continuous edge 2*zeta/tau = {wn_crit():.2f}; exact sampled boundary (h=1 ms) = {b_s:.2f}")
    print(f"  first wn with a sustained/growing tail (fit OK, sigma > -0.05 over t>7 s): {wn_onset}")
    print(f"  first wn with growth_class GROWING: {min(growing) if growing else None}")
    print(f"  first wn NOT settled (|e|>0.5 deg at t=10 s): {min(not_settled) if not_settled else None}")
    print(f"  INDETERMINATE fits (tau, wn): {indet}\n")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 9), sharex=True)
    for tau, c, lbl in ((0.0, C_NOLAG, "no lag"), (TAU, C_LAG, f"lag {TAU*1e3:.1f} ms")):
        rr = R[tau]
        w = np.array([r["wn"] for r in rr])
        ax1.plot(w, [r["overshoot"] for r in rr], color=c, lw=1.8, label=lbl)
        ts = np.array([r["t_settle"] if r["settled"] else np.nan for r in rr], float)
        ax2.plot(w, ts, color=c, lw=1.8, label=lbl)
        ns = ~np.array([r["settled"] for r in rr])
        if ns.any():
            ax2.plot(w[ns], np.full(ns.sum(), WN_T_END), "x", color=c, ms=7,
                     label=f"{lbl}: not settled within {WN_T_END:.0f} s")
    ax1.set_ylabel("Overshoot past target (deg)")
    ax1.set_title("Servo lag caps usable loop speed (theta0 = 10 deg, 1 kHz controller)")
    ax1.legend(fontsize=9, loc="upper left")
    ax1.grid(alpha=0.3)
    ax2.axhline(WN_T_END, color="k", lw=0.8, ls=":", alpha=0.7)
    ax2.set_ylabel("Settling time |e| < 0.5 deg (s)")
    ax2.set_xlabel("Design natural frequency  wn  (rad/s)")
    ax2.legend(fontsize=8.5, loc="upper left")
    ax2.grid(alpha=0.3)
    for ax in (ax1, ax2):
        ax.axvline(wn_crit(), color="k", lw=1.2, ls="--", alpha=0.8)
        ax.axvline(b_s, color="k", lw=1.6, ls="-", alpha=0.8)
        ax.axvline(wn_2nd, color="#8E44AD", lw=1.1, ls="--", alpha=0.7)
        ax.axvline(wn_z50, color=C_G, lw=1.1, ls="--", alpha=0.7)
    y1 = ax1.get_ylim()[1]
    ax1.text(wn_2nd - 1, y1 * 0.9, f"2nd-order\nbreaks ~{wn_2nd:.0f}", fontsize=7.5,
             color="#8E44AD", ha="right", va="top")
    ax1.text(wn_z50 + 1, y1 * 0.9, f"zeta_eff<0.5\n~{wn_z50:.0f}", fontsize=7.5, color=C_G, va="top")
    ax1.text(b_s - 1, y1 * 0.55, f"exact sampled\nboundary {b_s:.1f}", fontsize=8, ha="right", va="top")
    ax1.text(wn_crit() + 1, y1 * 0.55, f"continuous\n{wn_crit():.0f}", fontsize=8, ha="left", va="top")
    fig.tight_layout()
    path = FIG_DIR / "0.3-wn-sweep.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"  saved {path}\n")
    return dict(config=dict(theta0_deg=10.0, zeta=ZETA, tau=TAU, t_end=WN_T_END, dt=DT,
                            dt_ctrl=H_LOOP, fit_window=[WN_FIT_LO, WN_T_END],
                            sustained_rule="fit OK and sigma > -0.05 1/s"),
                exact_sampled_boundary=b_s, continuous_boundary=wn_crit(),
                wn_onset_sustained=wn_onset, wn_first_growing=min(growing) if growing else None,
                wn_first_not_settled=min(not_settled) if not_settled else None,
                indeterminate=indet, rows=rows)


# ===========================================================================
# ITEM 3 -- linear onset vs control rate (the "2.7x" result) and the
# finite-window experiment
# ===========================================================================
def _onset_job(args):
    """Sim's own linear boundary at controller period h and plant step h/N:
    bisection on the spectral radius of the identified one-period map."""
    from phase03_convergence import sim_boundary
    h, N, lo, hi = args
    return dict(h=h, N=N, wn=sim_boundary(N, lo=lo, hi=hi, h=h))


def _onset_confirm_job(args):
    """Time-domain confirmation 1 % either side of the measured boundary:
    tiny IC, clamp must stay inactive, fit must be determinate."""
    h, wn, side = args
    s = Scenario(name="o", theta0_deg=1e-5, wn=float(wn), zeta=ZETA, Ki=0.0, tau_servo=TAU,
                 dt=h / 32, dt_ctrl=h, t_end=6.0)
    hh = simulate(s)
    f = envelope_fit(*controller_samples(hh, "theta"), 0.3)
    return dict(h=h, wn=wn, side=side, clip_ticks=clamp_tick_count(hh), status=f.status,
                growth=growth_class(f), sigma=f.sigma)


def task_onset_linear(pool):
    """Reproduce the headline sampled-data comparison with the fixed tooling.

    For each controller period h: the continuous boundary 2*zeta/tau, the
    lumped-delay approximation 2*zeta/(tau + h/2), the exact sampled boundary,
    and the SIMULATED boundary (identified map at h/32 and h/64, Richardson).
    The headline ratio is (continuous - sampled) / (continuous - lumped): how
    much of the sampling-induced reduction the lumped tau + h/2 rule misses.
    """
    print("=== Item 3a: linear onset vs controller period (tiny IC, clamp never active) ===")
    hs = (0.0005, 0.001, 0.002)
    exact = {h: sampled_boundary(ZETA, h, TAU, k)[0] for h in hs}
    jobs = [(h, N, 0.9 * exact[h], 1.3 * exact[h]) for h in hs for N in (32, 64)]
    sims = pool.map(_onset_job, jobs)
    rows = []
    cont = 2 * ZETA / TAU
    print(f"  {'h (ms)':>7s} {'continuous':>11s} {'tau+h/2':>9s} {'exact':>9s} {'sim h/32':>9s} "
          f"{'sim h/64':>9s} {'Richardson':>11s} {'err %':>7s} {'ratio':>7s}")
    for h in hs:
        w32 = next(r["wn"] for r in sims if r["h"] == h and r["N"] == 32)
        w64 = next(r["wn"] for r in sims if r["h"] == h and r["N"] == 64)
        rich = 2 * w64 - w32
        lump = 2 * ZETA / (TAU + h / 2)
        ratio_exact = (cont - exact[h]) / (cont - lump)
        ratio_sim = (cont - rich) / (cont - lump)
        ratio_raw = (cont - w32) / (cont - lump)
        rows.append(dict(h=h, continuous=cont, lumped=lump, exact=exact[h], sim_h32=w32,
                         sim_h64=w64, sim_richardson=rich, ratio_exact=ratio_exact,
                         ratio_sim_richardson=ratio_sim, ratio_sim_raw_h32=ratio_raw))
        print(f"  {h*1e3:7.2f} {cont:11.4f} {lump:9.4f} {exact[h]:9.4f} {w32:9.4f} {w64:9.4f} "
              f"{rich:11.4f} {100*(rich-exact[h])/exact[h]:+7.3f} {ratio_sim:7.3f}")
    conf = pool.map(_onset_confirm_job, [(r["h"], r["sim_h32"] * f, side) for r in rows
                                         for f, side in ((0.99, "inside"), (1.01, "outside"))])
    for c in conf:
        assert c["clip_ticks"] == 0, "linear-onset confirmation clipped"
    print("  time-domain confirmation at h/32, +/-1 % about that level's boundary: " + ", ".join(
        f"h={c['h']*1e3:g}ms {c['side']}:{c['growth']}" for c in conf))
    print("  ratio = (continuous - boundary)/(continuous - lumped): how many times larger the\n"
          "  sampling-induced reduction is than the tau + h/2 rule predicts.\n")
    return dict(config=dict(zeta=ZETA, tau=TAU, controller_periods=hs, plant_steps="h/32 and h/64",
                            method="bisection on spectral radius of the sim's identified one-period map"),
                rows=rows, confirmation=conf)


def _unsettled_job(args):
    """True if a th0-deg IC is still outside the 0.5 deg band (target-relative,
    controller samples) anywhere in the last 20 % of a T-second window."""
    wn, T, th0, band = args
    s = Scenario(name="w", theta0_deg=th0, wn=float(wn), zeta=ZETA, Ki=0.0,
                 tau_servo=TAU, dt=DT, dt_ctrl=H_LOOP, t_end=T)
    h = simulate(s)
    tk, th = controller_samples(h, "theta")
    e = np.abs(np.rad2deg(th) - s.theta_cmd_deg)
    return dict(wn=float(wn), T=T, unsettled=bool(e[tk > 0.8 * T].max() > band))


ONSET_TS = [5, 10, 20, 40, 80]
ONSET_WNS = np.arange(100.0, 134.0, 1.0)


def task_onset_window(pool):
    b_s, _ = sampled_boundary(ZETA, H_LOOP, TAU, k)
    lump = 2 * ZETA / (TAU + H_LOOP / 2)
    print("=== Item 3b: apparent 10-deg-step 'onset' vs observation window ===")
    jobs = [(wn, T, 10.0, 0.5) for T in sorted(ONSET_TS, reverse=True) for wn in ONSET_WNS]
    res = pool.map(_unsettled_job, jobs, chunksize=1)        # heaviest first, balanced
    onset_T = []
    for T in ONSET_TS:
        uns = [r["wn"] for r in res if r["T"] == T and r["unsettled"]]
        onset_T.append(min(uns) if uns else np.nan)
        print(f"      T={T:3d}s -> first unsettled wn = {onset_T[-1]}")
    print(f"  exact sampled boundary {b_s:.2f}; tau+h/2 approximation {lump:.2f}; "
          f"continuous {wn_crit():.2f}")

    # Panel A: one gain below and one above the exact boundary, same 10 deg IC.
    # Both end inside the 0.5 deg band; only the first actually converges.
    panel = {}
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.2))
    for wn_a, c in ((112.0, C_NOLAG), (120.0, C_LAG)):
        sa = Scenario(name="a", theta0_deg=10.0, wn=wn_a, zeta=ZETA, Ki=0.0,
                      tau_servo=TAU, dt=DT, dt_ctrl=H_LOOP, t_end=80.0)
        ha = simulate(sa)
        ma = metrics(sa, ha)
        tk, th = controller_samples(ha, "theta")
        tc, ca = controller_samples(ha, "clamp_active")
        A = peak_amplitude(tk, th, 60.0, 80.0)
        late_clip = float(ca[tc > 60.0].mean())
        late_amp = float(np.rad2deg(A.mean)) if A.status == OK else None
        panel[str(wn_a)] = dict(settled_0p5=ma["settled"], t_settle=ma["t_settle"],
                                late_amplitude_deg=late_amp, amplitude_status=A.status,
                                late_clamp_fraction=late_clip)
        side = "below" if wn_a < b_s else "above"
        amp_txt = f"{late_amp:.3g} deg" if late_amp is not None else "INDETERMINATE"
        ax1.semilogy(tk, np.abs(np.rad2deg(th)) + 1e-12, color=c, lw=0.8,
                     label=f"wn = {wn_a:.0f} ({side} boundary): 'settled' at "
                           f"{ma['t_settle']:.1f} s; 60-80 s amplitude {amp_txt}, "
                           f"clamp active {100*late_clip:.0f} % of ticks")
    ax1.axhline(0.5, color="k", lw=1.0, ls=":")
    ax1.text(1, 0.6, "0.5 deg settling band", fontsize=8)
    ax1.set_ylim(1e-8, 30)
    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("|theta|  (deg, log scale)")
    ax1.set_title("10 deg IC: both runs end inside the band; only wn = 112 converges")
    ax1.legend(fontsize=7.5, loc="lower left")
    ax1.grid(alpha=0.3, which="both")
    ax2.plot(ONSET_TS, onset_T, "o-", color=C_LAG, lw=1.8, ms=7, label="first wn still outside 0.5 deg band")
    for y, ls, lbl in ((wn_crit(), "--", f"continuous 2 zeta/tau = {wn_crit():.1f}"),
                       (lump, ":", f"lumped tau + h/2 = {lump:.1f}"),
                       (b_s, "-", f"exact sampled boundary = {b_s:.1f}")):
        ax2.axhline(y, color="k", lw=1.1, ls=ls, label=lbl)
    ax2.set_xscale("log")
    ax2.set_xlabel("Observation window  T  (s)")
    ax2.set_ylabel("Apparent 10-deg-step onset  wn  (rad/s)")
    ax2.set_title("A settling-band test drifts PAST the linear boundary as T grows\n"
                  "(h = 1 ms, dt = 31.25 us): it cannot see a small saturated oscillation")
    ax2.legend(fontsize=8.5, loc="lower right")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    path = FIG_DIR / "0.3-onset-window.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"  saved {path}\n")
    return dict(config=dict(theta0_deg=10.0, band_deg=0.5, last_fraction=0.2, dt=DT, dt_ctrl=H_LOOP,
                            windows=ONSET_TS, wn_grid=[float(ONSET_WNS[0]), float(ONSET_WNS[-1]), 1.0]),
                onset_vs_T=dict(zip(map(str, ONSET_TS), onset_T)), exact_sampled_boundary=b_s,
                lumped=lump, panel_a=panel)


# ===========================================================================
# TASK 3 -- windup at theta0=30 with bias: time-in-saturation with vs without lag
# ===========================================================================
def task3_windup():
    print("=== Task 3: windup at theta0=30, +0.2 N*m bias, Ki=0.3 (clamp_then_lag) ===")
    print(f"  h = {H_FAST*1e3:.2f} ms, dt = {DT*1e6:.2f} us")
    results, out = {}, {}
    for aw in ("none", "conditional"):
        base = Scenario(name=f"windup-{aw}", theta0_deg=30.0, Ki=0.3,
                        bias_torque=0.2, antiwindup=aw, t_end=5.0, dt=DT, dt_ctrl=H_FAST)
        (s0, h0, m0), (s1, h1, m1) = _pair(base)
        results[aw] = (s0, h0, m0, s1, h1, m1)
        out[aw] = dict(scenario=_cfg(base), no_lag=m0, lag=m1)
        print(f"  antiwindup={aw:12s}: firmware-clamp time no-lag {m0['clip_time']*1e3:5.1f} ms"
              f" -> lag {m1['clip_time']*1e3:5.1f} ms | near-rail no-lag "
              f"{m0['rail_time']*1e3:5.1f} ms -> lag {m1['rail_time']*1e3:5.1f} ms")
        print(f"                       overshoot no-lag {m0['overshoot']:.3f} -> lag {m1['overshoot']:.3f} deg")
    print()

    s0, h0, m0, s1, h1, m1 = results["conditional"]
    lim = s1.gimbal_limit_deg
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    ax1.plot(*controller_samples(h0, "theta"), color=C_NOLAG, lw=1.8, label="no lag")
    ax1.plot(*controller_samples(h1, "theta"), color=C_LAG, lw=1.8, label="lag")
    for ln in ax1.get_lines():
        ln.set_ydata(np.rad2deg(ln.get_ydata()))
    ax1.relim(); ax1.autoscale_view()
    ax1.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax1.set_ylabel("Pitch  theta  (deg)")
    ax1.set_title("Windup at theta0=30 (bias 0.2 N*m, conditional anti-windup, clamp_then_lag):\n"
                  f"clamp time {m0['clip_time']*1e3:.1f} -> {m1['clip_time']*1e3:.1f} ms, "
                  f"near-rail time {m0['rail_time']*1e3:.1f} -> {m1['rail_time']*1e3:.1f} ms")
    ax1.legend(fontsize=9, loc="upper right")
    ax1.grid(alpha=0.3)
    # Shading uses the SAME near-rail rule as the metric (RAIL_FRACTION * limit).
    tk1, act1 = controller_samples(h1, "delta_act")
    railed1 = np.abs(act1) >= 0.99 * np.deg2rad(lim)
    assert abs(railed1.sum() * H_FAST - m1["rail_time"]) < 1e-12
    tk0, act0 = controller_samples(h0, "delta_act")
    ax2.plot(tk0, np.rad2deg(act0), color=C_NOLAG, lw=1.8, label=f"no lag: near rail {m0['rail_time']*1e3:.1f} ms")
    tc1, cmd1 = controller_samples(h1, "delta_cmd")
    ax2.step(tc1, np.rad2deg(cmd1), where="post", color=C_LAG, lw=0.9, ls="--")
    ax2.plot(tk1, np.rad2deg(act1), color=C_LAG, lw=1.8, label=f"lag: near rail {m1['rail_time']*1e3:.1f} ms")
    ax2.fill_between(tk1, -lim, lim, where=railed1, color=C_LAG, alpha=0.12, step="mid", lw=0)
    for sname in (lim, -lim):
        ax2.axhline(sname, color=C_LIMIT, lw=0.8, ls="--", alpha=0.6)
    ax2.set_ylabel("Gimbal  delta  (deg)\ncmd dashed / act solid")
    ax2.set_ylim(-lim - 1, lim + 1)
    ax2.legend(fontsize=9, loc="upper right")
    ax2.grid(alpha=0.3)
    ax3.plot(h0["t"], np.rad2deg(h0["i_term"]), color=C_NOLAG, lw=1.6)
    ax3.plot(h1["t"], np.rad2deg(h1["i_term"]), color=C_LAG, lw=1.6)
    ax3.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax3.set_ylabel("Integrator term\n(deg of gimbal)")
    ax3.set_xlabel("Time (s)")
    ax3.grid(alpha=0.3)
    fig.tight_layout()
    path = FIG_DIR / "0.3-windup-lag.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"  saved {path}\n")
    return out


# ===========================================================================
# TASK 4 -- recoverable envelope, tau=0 vs tau=10.6 ms (clamp_then_lag)
# ===========================================================================
def _env_job(args):
    tau, wn, th0, om0 = args
    scn = dataclasses.replace(ENV_BASE, theta0_deg=float(th0), omega0_deg=float(om0),
                              wn=wn, tau_servo=tau, dt=DT, dt_ctrl=H_LOOP)
    return bool(classify(simulate(scn)))


def _sweep_envelope(pool, tau, wn):
    jobs = [(tau, wn, th0, om0) for om0 in OMEGA0_DEG for th0 in THETA0_DEG]
    flat = pool.map(_env_job, jobs, chunksize=8)
    print(f"  wn={wn:4.0f} tau={tau*1e3:4.1f}ms: {sum(flat)} / {len(flat)} recovered")
    return np.array(flat, dtype=bool).reshape(len(OMEGA0_DEG), len(THETA0_DEG))


def _plot_envelope(env0, env1, wn, path):
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch
    n0, n1 = int(env0.sum()), int(env1.sum())
    fig, ax = plt.subplots(figsize=(9.5, 7))
    dx = THETA0_DEG[1] - THETA0_DEG[0]; dy = OMEGA0_DEG[1] - OMEGA0_DEG[0]
    xe = np.concatenate([THETA0_DEG - dx / 2, [THETA0_DEG[-1] + dx / 2]])
    ye = np.concatenate([OMEGA0_DEG - dy / 2, [OMEGA0_DEG[-1] + dy / 2]])
    ax.pcolormesh(xe, ye, env1.astype(int), cmap=ListedColormap([C_LAG, C_NOLAG]), vmin=0, vmax=1,
                  alpha=0.85, rasterized=True)
    ax.contour(THETA0_DEG, OMEGA0_DEG, env0.astype(float), levels=[0.5], colors="k", linewidths=1.6)
    ax.set_xlim(xe[0], xe[-1]); ax.set_ylim(ye[0], ye[-1])
    ax.axhline(0, color="k", lw=0.6, alpha=0.4)
    ax.set_xlabel("Initial pitch angle  theta0  (deg)")
    ax.set_ylabel("Initial pitch rate  omega0  (deg/s)")
    pct = 100.0 * (n1 - n0) / n0
    ax.set_title(f"Recoverable envelope, PID + conditional AW, wn={wn:.0f} rad/s, tau={TAU*1e3:.1f} ms\n"
                 f"{n0} -> {n1} recoverable ({pct:+.1f} %)   [h = 1 ms, dt = {DT*1e6:.2f} us]")
    ax.legend(handles=[Patch(fc=C_NOLAG, label="recovered WITH lag"),
                       Patch(fc=C_LAG, label="failed WITH lag"),
                       plt.Line2D([], [], color="k", lw=1.6, label=f"no-lag boundary (wn={wn:.0f})")],
              loc="upper right", fontsize=9, framealpha=0.95)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"  saved {path}  ({n0} -> {n1}, {pct:+.1f}%)")
    return n0, n1


def task4_envelope(pool):
    print("=== Task 4: recoverable envelope, lag vs no-lag (clamp_then_lag) ===")
    out = {}
    for wn, name in ((6.0, "0.3-envelope-lag.png"), (40.0, "0.3-envelope-fast.png")):
        e0 = _sweep_envelope(pool, 0.0, wn)
        e1 = _sweep_envelope(pool, TAU, wn)
        n0, n1 = _plot_envelope(e0, e1, wn, FIG_DIR / name)
        out[f"wn_{wn:g}"] = dict(no_lag=n0, lag=n1, grid_size=int(e0.size),
                                 grid_no_lag=["".join("1" if v else "0" for v in row) for row in e0],
                                 grid_lag=["".join("1" if v else "0" for v in row) for row in e1])
    out["config"] = dict(base=_cfg(dataclasses.replace(ENV_BASE, dt=DT, dt_ctrl=H_LOOP)),
                         theta0_deg=[float(THETA0_DEG[0]), float(THETA0_DEG[-1]), 1.0],
                         omega0_deg=[float(OMEGA0_DEG[0]), float(OMEGA0_DEG[-1]), 5.0],
                         grid_rows="omega0", grid_cols="theta0")
    print()
    return out


if __name__ == "__main__":
    # The tracked results (configs + numbers + revision) are written by
    # sim/phase03_snapshot.py, which calls every task below.
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    with Pool() as pool:
        task_zeta()
        task1_baseline()
        task2_wn_sweep(pool)
        task_onset_linear(pool)
        task_onset_window(pool)
        task3_windup()
        task4_envelope(pool)
    print("Phase 0.3 servo_lag tasks done.")
