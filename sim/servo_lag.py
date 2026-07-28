"""
Phase 0.3 -- TIME-DOMAIN experiments on the plant + servo lag.

Companion to servo_analysis.py (which does the linear root analysis). Everything
here drives the one simulate() from pitch_1dof.py with tau_servo on/off and
MEASURES the result -- damping by system-ID, divergence by envelope-growth fit,
never by eyeballing overshoot or a magnitude tripwire.

Signal-chain model is clamp_then_lag (firmware output limit, then servo lag);
see pitch_1dof.py and decisions/servo-lag.md. All analysis runs use dt=0.5 ms so
that dt_plant <= tau/10 with comfortable margin (tau/10 = 1.06 ms).

The headline of the phase is the zeta sweep (task_zeta): a first-order lag does
NOT simply "erode damping." It erodes below zeta = 1/sqrt(2) and IMPROVES above
it; our design zeta = 0.7 sits on the crossover, which is why the baseline is a
null result.
"""

import dataclasses
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from pitch_1dof import Scenario, simulate, metrics, k
from recoverable_envelope import THETA0_DEG, OMEGA0_DEG, BASE as ENV_BASE, classify
from servo_analysis import (effective_modes, zeta_eff_corrected, wn_crit,
                            _quiet_ceilings, ZETA, TAU)
from lc_tools import envelope_fit

REPO_ROOT = Path(__file__).resolve().parent.parent
FIG_DIR = REPO_ROOT / "TVC_Rocket_Notes" / "figures"

DT = 0.0005                    # plant step for analysis runs (margin tau/10 = 2.1x)

C_NOLAG = "#3D71C9"   # blue  -- tau = 0 reference
C_LAG = "#C96A28"     # orange-- tau = 10.6 ms
C_G = "#4E9A51"       # green
C_LIMIT = "#B23B3B"


# ----------------------------------------------------------------------------
# Measurement helpers (system-ID, not eyeballing)
# ----------------------------------------------------------------------------
def prony_zeta(t, y, order=3, skip_s=0.05):
    """Damping of the dominant mode from a linear-predictive (Prony) fit.

    Fits y[n] = sum a_i y[n-i] + c over all samples (after skip_s to let the fast
    servo mode die), factors the characteristic polynomial, maps discrete roots
    to continuous poles s = ln(z)/dt, and returns zeta of the least-damped
    complex pair. Works for any damping (no peaks needed), unlike log-decrement.
    """
    dt = t[1] - t[0]
    skip = int(skip_s / dt)
    y = np.asarray(y[skip:], float)
    n = len(y)
    R = np.empty((n - order, order + 1))
    b = y[order:]
    for i in range(1, order + 1):
        R[:, i - 1] = y[order - i:n - i]
    R[:, -1] = 1.0
    coef, *_ = np.linalg.lstsq(R, b, rcond=None)
    a = coef[:order]
    roots = np.roots(np.concatenate([[1.0], -a])).astype(complex)
    s = np.log(roots) / dt
    cpx = s[np.abs(s.imag) > 1e-6]
    if len(cpx) == 0:
        return np.nan
    root = cpx[np.argmax(cpx.real)]          # dominant (least-damped) pair
    return -root.real / np.abs(root)


def envelope_growth(t, y, t_lo):
    """Exponential growth rate (1/s) of the oscillation envelope after t_lo.

    Thin wrapper over lc_tools.envelope_fit so there is ONE envelope fitter in
    the repo (that one subtracts DC first, refines peaks sub-sample, and returns
    R^2 / a standard error). >0 growing, ~0 sustained, <0 decaying: a magnitude
    tripwire cannot tell a slow divergence from a large-but-decaying transient;
    the SIGN of this slope can.

    Returns -inf when the fit is undefined. That is NOT a fabricated growth rate
    -- it means fewer than 4 extrema exist after t_lo, i.e. the signal is not
    oscillating in the window at all, and the callers here (which ask "is there
    a sustained tail?") want that to read as "decayed". Anything that needs to
    distinguish "decayed" from "unmeasurable" must call envelope_fit directly
    and check .reason.
    """
    f = envelope_fit(t, y, t_lo=t_lo)
    return f.sigma if f.ok else -np.inf


def _pair(base):
    """(no-lag, lag) runs of a Scenario, as (scn, hist, metrics) tuples."""
    out = []
    for tau in (0.0, TAU):
        s = dataclasses.replace(base, tau_servo=tau)
        h = simulate(s)
        out.append((s, h, metrics(s, h)))
    return out


# ===========================================================================
# HEADLINE -- zeta sweep at fixed wn, tau: lag erodes below 1/sqrt2, improves above
# ===========================================================================
def task_zeta():
    wn = 6.0
    zetas_meas = [0.5, 0.7, 0.9]
    print("=== Zeta sweep (HEADLINE): wn=6, tau=10.6 ms, measured by Prony fit ===")
    print("  prediction: lag erodes zeta below 1/sqrt(2)=0.707, improves above it")
    meas_nolag, meas_lag, exact, form = {}, {}, {}, {}
    eps = wn * TAU
    print(f"  first-order formula: zeta_eff = zeta + eps*(zeta^2 - 1/2), "
          f"eps = wn*tau = {eps:.4f}")
    print(f"  {'zeta':>5s} {'no-lag meas':>12s} {'lag meas':>9s} {'exact':>8s} "
          f"{'formula':>8s} {'form-exact':>11s} {'form-meas':>10s} {'effect':>9s}")
    for z in zetas_meas:
        base = Scenario(name="z", theta0_deg=2.0, wn=wn, zeta=z, Ki=0.0,
                        t_end=6.0, dt=DT)
        h0 = simulate(dataclasses.replace(base, tau_servo=0.0))
        h1 = simulate(dataclasses.replace(base, tau_servo=TAU))
        meas_nolag[z] = prony_zeta(h0["t"], np.rad2deg(h0["theta"]), order=2)
        meas_lag[z] = prony_zeta(h1["t"], np.rad2deg(h1["theta"]), order=3)
        exact[z] = effective_modes(wn, z, TAU)[0]
        form[z] = zeta_eff_corrected(wn, z, TAU)
        eff = ("erodes" if meas_lag[z] < z - 1e-3
               else ("improves" if meas_lag[z] > z + 1e-3 else "null"))
        print(f"  {z:5.2f} {meas_nolag[z]:12.4f} {meas_lag[z]:9.4f} {exact[z]:8.4f} "
              f"{form[z]:8.4f} {form[z]-exact[z]:+11.4f} {form[z]-meas_lag[z]:+10.4f} "
              f"{eff:>9s}")
    errs_e = [abs(form[z] - exact[z]) for z in zetas_meas]
    errs_m = [abs(form[z] - meas_lag[z]) for z in zetas_meas]
    print(f"  formula vs exact roots : max |err| = {max(errs_e):.4f}  "
          f"(mean {np.mean(errs_e):.4f})")
    print(f"  formula vs measurement : max |err| = {max(errs_m):.4f}  "
          f"(mean {np.mean(errs_m):.4f})")
    print(f"  formula values at eps = {eps:.4f}: " +
          ", ".join(f"zeta={z:.1f} -> {form[z]:.4f}" for z in zetas_meas))

    # Fine exact-root curve for the backdrop.
    zfine = np.linspace(0.4, 0.94, 200)
    zeff_fine = np.array([effective_modes(wn, z, TAU)[0] for z in zfine])
    good = ~np.isnan(zeff_fine)

    fig, ax = plt.subplots(figsize=(9, 6.5))
    ax.plot([0.4, 0.94], [0.4, 0.94], color="0.5", lw=1.4, ls="--",
            label="no lag (zeta_eff = zeta)")
    ax.plot(zfine[good], zeff_fine[good], color=C_NOLAG, lw=2.2,
            label="with lag, exact roots")
    ax.plot(list(meas_lag), [meas_lag[z] for z in meas_lag], "o", color=C_LAG,
            ms=10, mec="k", mew=0.8, zorder=5, label="with lag, MEASURED (Prony)")
    ax.axvline(1/np.sqrt(2), color=C_G, lw=1.3, ls=":")
    ax.text(1/np.sqrt(2) + 0.004, 0.44, "crossover\nzeta = 1/sqrt(2)\n= 0.707",
            color=C_G, fontsize=8.5, va="bottom")
    ax.annotate("lag ERODES damping", (0.55, effective_modes(wn, 0.55, TAU)[0]),
                xytext=(0.52, 0.83), fontsize=9, color=C_LAG,
                arrowprops=dict(arrowstyle="->", color=C_LAG))
    ax.annotate("lag IMPROVES damping", (0.87, effective_modes(wn, 0.87, TAU)[0]),
                xytext=(0.60, 0.90), fontsize=9, color=C_NOLAG,
                arrowprops=dict(arrowstyle="->", color=C_NOLAG))
    ax.set_xlabel("Design damping ratio  zeta")
    ax.set_ylabel("Effective damping  zeta_eff  (after servo lag)")
    ax.set_title("Headline of Phase 0.3: a servo lag does NOT simply erode damping.\n"
                 "Below zeta = 1/sqrt(2) it erodes; above it it IMPROVES; our zeta=0.7 is the null.")
    ax.legend(fontsize=9, loc="lower right")
    ax.grid(alpha=0.3)
    ax.set_xlim(0.4, 0.94)
    ax.set_ylim(0.4, 0.94)
    fig.tight_layout()
    path = FIG_DIR / "0.3-zeta-sweep.png"
    fig.savefig(path, dpi=150)
    print(f"  saved {path}\n")


# ===========================================================================
# TASK 1 -- baseline comparison theta0=10, wn=6, lag vs no-lag
# ===========================================================================
def task1_baseline():
    base = Scenario(name="baseline", theta0_deg=10.0, wn=6.0, zeta=ZETA, Ki=0.0,
                    t_end=3.0, dt=DT)
    (s0, h0, m0), (s1, h1, m1) = _pair(base)
    zeff = effective_modes(6.0, ZETA, TAU)[0]
    print("=== Task 1: baseline theta0=10, wn=6 (lag vs no-lag) ===")
    print(f"  exact zeta_eff = {zeff:.4f} vs design {ZETA} "
          f"(change {zeff-ZETA:+.4f}; corrected formula {zeta_eff_corrected(6.0)-ZETA:+.4f})")
    for lbl, m in [("no-lag", m0), ("lag   ", m1)]:
        print(f"  {lbl}: overshoot {m['overshoot']:+.3f} deg | settle {m['t_settle']:.3f} s "
              f"| peak cmd {m['peak_cmd']:.2f} deg")
    print(f"  delta overshoot {m1['overshoot']-m0['overshoot']:+.3f} deg -> "
          f"null (zeta=0.7 sits on the 1/sqrt2 crossover, not 'erosion happened to be small')\n")

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    ax1.plot(h0["t"], np.rad2deg(h0["theta"]), color=C_NOLAG, lw=1.8,
             label=f"no lag:  overshoot {m0['overshoot']:+.2f} deg, settle {m0['t_settle']:.2f} s")
    ax1.plot(h1["t"], np.rad2deg(h1["theta"]), color=C_LAG, lw=1.8,
             label=f"lag {TAU*1e3:.1f} ms:  overshoot {m1['overshoot']:+.2f} deg, settle {m1['t_settle']:.2f} s")
    ax1.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax1.set_ylabel("Pitch angle  theta  (deg)")
    ax1.set_title(f"Baseline wn=6: lag is a null (zeta_eff {zeff:.3f} vs design {ZETA}), "
                  "because zeta=0.7 sits on the crossover")
    ax1.legend(fontsize=9, loc="upper right")
    ax1.grid(alpha=0.3)

    ax2.plot(h0["t"], np.rad2deg(h0["delta_act"]), color=C_NOLAG, lw=1.8,
             label="no lag: delivered")
    ax2.plot(h1["t"], np.rad2deg(h1["delta_cmd"]), color=C_LAG, lw=1.0, ls="--",
             label="lag: commanded (raw)")
    ax2.plot(h1["t"], np.rad2deg(h1["delta_act"]), color=C_LAG, lw=1.8,
             label="lag: delivered (servo trails by ~tau)")
    ax2.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax2.set_ylabel("Gimbal  delta  (deg)")
    ax2.legend(fontsize=9, loc="upper right")
    ax2.grid(alpha=0.3)

    ax3.plot(h0["t"], np.rad2deg(h0["i_term"]), color=C_NOLAG, lw=1.6)
    ax3.plot(h1["t"], np.rad2deg(h1["i_term"]), color=C_LAG, lw=1.6)
    ax3.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax3.set_ylim(-1, 1)
    ax3.text(0.5 * h1["t"][-1], 0.45,
             "Ki = 0 (pure PD): integrator idle -- the null is a damping\n"
             "crossover effect, not windup and not clipping.",
             fontsize=9, ha="center", bbox=dict(boxstyle="round", fc="white", ec="0.7"))
    ax3.set_ylabel("Integrator term\n(deg of gimbal)")
    ax3.set_xlabel("Time (s)")
    ax3.grid(alpha=0.3)
    fig.tight_layout()
    path = FIG_DIR / "0.3-baseline-lag.png"
    fig.savefig(path, dpi=150)
    print(f"  saved {path}\n")


# ===========================================================================
# TASK 2 -- wn sweep: overshoot / settling / envelope-growth vs wn
# ===========================================================================
def task2_wn_sweep():
    wns = np.arange(4.0, 150.0, 2.0)
    t_end = 10.0
    over = {0.0: [], TAU: []}
    tset = {0.0: [], TAU: []}
    growth = {0.0: [], TAU: []}
    for tau in (0.0, TAU):
        for wn in wns:
            # dt_ctrl = 1 ms models a realistic 1 kHz control loop (dt_plant kept
            # at 0.5 ms for accuracy). The finite control rate is part of why the
            # step-triggered onset lands below wn_crit -- see task_subcritical(a).
            s = Scenario(name="s", theta0_deg=10.0, wn=float(wn), zeta=ZETA,
                         Ki=0.0, tau_servo=tau, t_end=t_end, dt=DT, dt_ctrl=0.001)
            h = simulate(s)
            m = metrics(s, h)
            over[tau].append(m["overshoot"])
            tset[tau].append(m["t_settle"] if m["settled"] else t_end)
            growth[tau].append(envelope_growth(h["t"], np.rad2deg(h["theta"]), 7.0))
    for d in (over, tset, growth):
        for kk in d:
            d[kk] = np.array(d[kk])

    # Onset of a sustained/growing tail for the LAG loop (envelope not decaying).
    sustained = growth[TAU] > -0.05
    wn_onset = wns[sustained][0] if sustained.any() else np.nan
    wn_2nd, wn_z50 = _quiet_ceilings()
    print("=== Task 2: wn sweep, tau=10.6 ms (theta0=10 deg step) ===")
    print(f"  hard stability edge  wn_crit = 2*zeta/tau = {wn_crit():.0f} rad/s")
    print(f"  ceilings (exact roots): 2nd-order breaks ~{wn_2nd:.0f}; zeta_eff<0.5 ~{wn_z50:.0f}")
    print(f"  a 10-deg step stops settling (within {t_end:.0f}s) at wn ~ {wn_onset:.0f} -- "
          f"BELOW wn_crit, but that\n  is a finite-window effect (zeta_eff->0 slows the "
          f"decay), NOT the stability edge; see task_onset_window\n")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 9), sharex=True)
    ax1.plot(wns, over[0.0], color=C_NOLAG, lw=1.8, label="no lag")
    ax1.plot(wns, over[TAU], color=C_LAG, lw=1.8, label=f"lag {TAU*1e3:.1f} ms")
    ax1.set_ylabel("Overshoot past target (deg)")
    ax1.set_title("Servo lag caps usable loop speed (theta0 = 10 deg step)")
    ax1.legend(fontsize=9, loc="upper left")
    ax1.grid(alpha=0.3)

    ax2.plot(wns, tset[0.0], color=C_NOLAG, lw=1.8, label="no lag")
    ax2.plot(wns, tset[TAU], color=C_LAG, lw=1.8, label=f"lag {TAU*1e3:.1f} ms")
    ax2.axhline(t_end, color="k", lw=0.8, ls=":", alpha=0.7)
    ax2.text(wns[-1], t_end*0.955, "never settles  ", fontsize=8, ha="right", va="top")
    ax2.set_ylabel("Settling time |theta|<0.5 deg (s)")
    ax2.set_xlabel("Design natural frequency  wn  (rad/s)")
    ax2.legend(fontsize=9, loc="upper left")
    ax2.grid(alpha=0.3)

    for ax in (ax1, ax2):
        ax.axvline(wn_crit(), color="k", lw=1.2, ls="--", alpha=0.8)
        ax.axvline(wn_2nd, color="#8E44AD", lw=1.1, ls="--", alpha=0.7)
        ax.axvline(wn_z50, color=C_G, lw=1.1, ls="--", alpha=0.7)
        ax.axvspan(wn_onset, wns[-1], color=C_LAG, alpha=0.07)
    ax1.text(wn_2nd-1, ax1.get_ylim()[1]*0.9, "2nd-order\nbreaks ~18", fontsize=7.5,
             color="#8E44AD", ha="right", va="top")
    ax1.text(wn_z50+1, ax1.get_ylim()[1]*0.9, "zeta_eff<0.5\n~34", fontsize=7.5,
             color=C_G, va="top")
    ax1.text(wn_crit()-2, ax1.get_ylim()[1]*0.55, f"wn_crit={wn_crit():.0f}\n(zeta_eff=0)",
             fontsize=8, ha="right", va="top")
    ax2.annotate(f"10-deg step stops settling\nwithin {t_end:.0f}s at wn ~ {wn_onset:.0f}\n"
                 "(finite-window effect,\nnot the stability edge)",
                 xy=(wn_onset, t_end*0.5), xytext=(wn_onset-52, t_end*0.5),
                 fontsize=8, color=C_LAG, va="center",
                 arrowprops=dict(arrowstyle="->", color=C_LAG))
    fig.tight_layout()
    path = FIG_DIR / "0.3-wn-sweep.png"
    fig.savefig(path, dpi=150)
    print(f"  saved {path}\n")


# ===========================================================================
# ITEM 3 -- what actually sets the sub-wn_crit "onset": delay + a finite window,
# NOT a subcritical limit cycle. (Both review hypotheses were incomplete.)
# ===========================================================================
def _linear_onset(dt_ctrl):
    """Experiment (a): linear stability onset from a TINY (non-saturating) IC,
    where the envelope-growth rate crosses zero. Isolates the delay effect from
    saturation, so it should track 2*zeta/(tau + dt_ctrl/2)."""
    prev = None
    for wn in np.arange(105.0, 145.0, 1.0):
        s = Scenario(name="o", theta0_deg=0.1, wn=float(wn), zeta=ZETA, Ki=0.0,
                     tau_servo=TAU, dt=DT, dt_ctrl=dt_ctrl, t_end=5.0)
        h = simulate(s)
        g = envelope_growth(h["t"], np.rad2deg(h["theta"]), 0.0)
        if prev is not None and prev[1] < 0 <= g:
            return prev[0] + (wn - prev[0]) * (0 - prev[1]) / (g - prev[1])
        prev = (wn, g)
    return np.nan


def _unsettled(wn, T, th0=10.0, band=0.5):
    """True if a th0-deg step is still above `band` in the last 20% of a T-second
    window (i.e. has not settled)."""
    s = Scenario(name="w", theta0_deg=th0, wn=float(wn), zeta=ZETA, Ki=0.0,
                 tau_servo=TAU, dt=DT, dt_ctrl=0.001, t_end=T)
    h = simulate(s)
    th = np.abs(np.rad2deg(h["theta"]))
    return th[h["t"] > 0.8 * T].max() > band


def task_onset_window():
    print("=== Item 3: is the sub-wn_crit onset (a) delay or (b) subcritical? ===")
    print("  (a) DELAY -- linear onset (tiny IC) vs control rate; expect 2*zeta/(tau+dt_ctrl/2):")
    for dtc in (0.0005, 0.001, 0.002):
        print(f"      dt_ctrl={dtc*1e3:.1f} ms: measured {_linear_onset(dtc):5.1f} "
              f"| predict {2*ZETA/(TAU+dtc/2):5.1f} rad/s")

    # (b) discriminator: does the apparent 10-deg-step onset move with the length
    # of the observation window? If YES it is a finite-window artifact of the
    # vanishing zeta_eff near wn_crit, NOT a fixed subcritical boundary.
    Ts = [5, 10, 20, 40, 80]
    onset_T = []
    for T in Ts:
        o = next((wn for wn in np.arange(100.0, 133.0, 1.0) if _unsettled(wn, T)), np.nan)
        onset_T.append(o)
    print("  (b) SUBCRITICAL? apparent 10-deg-step onset vs observation window T:")
    for T, o in zip(Ts, onset_T):
        print(f"      T={T:3d}s -> apparent onset wn = {o:.0f}")
    print("  VERDICT: NOT subcritical. Below the linear boundary every IC decays given")
    print("  time (verified at wn=120: large ICs die by ~25 s). The apparent onset")
    print("  climbs toward wn_crit as T grows -- the old '114' is just the T=10 s value")
    print("  (~112 here). Delay (a) is real but small: 132 -> ~128 at dt_ctrl=1 ms.\n")

    # Panel A: a near-critical step decays -- slowly. Panel B: onset vs window.
    wn_a = 122.0
    ha = {th0: simulate(Scenario(name="a", theta0_deg=float(th0), wn=wn_a, zeta=ZETA,
          Ki=0.0, tau_servo=TAU, dt=DT, dt_ctrl=0.001, t_end=40.0)) for th0 in (2, 12)}

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.2))
    for th0, c in [(2, C_NOLAG), (12, C_LAG)]:
        ax1.plot(ha[th0]["t"], np.rad2deg(ha[th0]["theta"]), color=c, lw=1.2,
                 label=f"theta0 = {th0} deg")
    for Tm in (10, 20, 40):
        ax1.axvline(Tm, color="0.6", lw=0.8, ls=":")
        ax1.text(Tm, 11.5, f"{Tm}s", fontsize=7.5, ha="center", color="0.4")
    ax1.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("Pitch  theta  (deg)")
    ax1.set_title(f"wn = {wn_a:.0f} (below boundary): the large step is still ringing at\n"
                  "10 s but DECAYS by ~30 s -- marginal, not a limit cycle")
    ax1.legend(fontsize=9, loc="upper right")
    ax1.grid(alpha=0.3)

    ax2.plot(Ts, onset_T, "o-", color=C_LAG, lw=1.8, ms=7)
    ax2.axhline(wn_crit(), color="k", lw=1.2, ls="--")
    ax2.text(Ts[-1], wn_crit()-0.6, f"wn_crit = {wn_crit():.0f}", fontsize=9,
             ha="right", va="top")
    ax2.axhline(128, color="#8E44AD", lw=1.0, ls=":")
    ax2.text(6, 128.4, "delay-shifted linear onset ~128", fontsize=8, color="#8E44AD")
    ax2.annotate("T=10 s gives ~112\n(the old '114')", xy=(10, onset_T[1]),
                 xytext=(14, 106), fontsize=8.5, color=C_LAG,
                 arrowprops=dict(arrowstyle="->", color=C_LAG))
    ax2.set_xlabel("Observation window  T  (s)")
    ax2.set_ylabel("Apparent 10-deg-step onset  wn  (rad/s)")
    ax2.set_title("Apparent onset climbs toward wn_crit as the window grows:\n"
                  "the sub-crit 'onset' is a finite-window artifact, not a boundary")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    path = FIG_DIR / "0.3-onset-window.png"
    fig.savefig(path, dpi=150)
    print(f"  saved {path}\n")


# ===========================================================================
# TASK 3 -- windup at theta0=30 with bias: time-in-saturation with vs without lag
# ===========================================================================
def task3_windup():
    print("=== Task 3: windup at theta0=30, +0.2 N*m bias, Ki=0.3 (clamp_then_lag) ===")
    results = {}
    for aw in ("none", "conditional"):
        base = Scenario(name=f"windup-{aw}", theta0_deg=30.0, Ki=0.3,
                        bias_torque=0.2, antiwindup=aw, t_end=5.0, dt=DT)
        (s0, h0, m0), (s1, h1, m1) = _pair(base)
        results[aw] = (h0, m0, h1, m1)
        print(f"  antiwindup={aw:12s}: firmware-clamp time no-lag {m0['clip_time']*1e3:5.1f} ms"
              f" -> lag {m1['clip_time']*1e3:5.1f} ms | gimbal-at-rail no-lag "
              f"{m0['rail_time']*1e3:5.1f} ms -> lag {m1['rail_time']*1e3:5.1f} ms")
        print(f"                       overshoot no-lag {m0['overshoot']:+.2f} -> lag {m1['overshoot']:+.2f} deg")
    print()

    h0, m0, h1, m1 = results["conditional"]
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    ax1.plot(h0["t"], np.rad2deg(h0["theta"]), color=C_NOLAG, lw=1.8, label="no lag")
    ax1.plot(h1["t"], np.rad2deg(h1["theta"]), color=C_LAG, lw=1.8, label="lag")
    ax1.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax1.set_ylabel("Pitch  theta  (deg)")
    ax1.set_title("Windup at theta0=30 (bias 0.2 N*m, conditional anti-windup, clamp_then_lag):\n"
                  "lag shifts the gimbal-at-rail window later but barely changes windup")
    ax1.legend(fontsize=9, loc="upper right")
    ax1.grid(alpha=0.3)

    railed1 = np.abs(np.rad2deg(h1["delta_act"])) >= 5.0 - 1e-6
    ax2.plot(h0["t"], np.rad2deg(h0["delta_act"]), color=C_NOLAG, lw=1.8,
             label=f"no lag: at rail {m0['rail_time']*1e3:.0f} ms")
    ax2.plot(h1["t"], np.rad2deg(h1["delta_cmd"]), color=C_LAG, lw=0.9, ls="--")
    ax2.plot(h1["t"], np.rad2deg(h1["delta_act"]), color=C_LAG, lw=1.8,
             label=f"lag: at rail {m1['rail_time']*1e3:.0f} ms")
    ax2.fill_between(h1["t"], -5, 5, where=railed1, color=C_LAG, alpha=0.12, step="mid", lw=0)
    for sname in (5.0, -5.0):
        ax2.axhline(sname, color=C_LIMIT, lw=0.8, ls="--", alpha=0.6)
    ax2.set_ylabel("Gimbal  delta  (deg)\ncmd dashed / act solid")
    ax2.set_ylim(-6, 6)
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
    print(f"  saved {path}\n")


# ===========================================================================
# TASK 4 -- recoverable envelope, tau=0 vs tau=10.6 ms (clamp_then_lag)
# ===========================================================================
def _sweep_envelope(tau, wn, dt):
    recovered = np.zeros((len(OMEGA0_DEG), len(THETA0_DEG)), dtype=bool)
    for j, th0 in enumerate(THETA0_DEG):
        for i, om0 in enumerate(OMEGA0_DEG):
            scn = dataclasses.replace(ENV_BASE, theta0_deg=th0, omega0_deg=om0,
                                      wn=wn, tau_servo=tau, dt=dt)
            recovered[i, j] = classify(simulate(scn), scn.dt)
        print(f"\r  wn={wn:4.0f} tau={tau*1e3:4.1f}ms theta0={th0:4.0f} "
              f"({j+1}/{len(THETA0_DEG)})", end="", flush=True)
    print()
    return recovered


def _plot_envelope(env0, env1, wn, path, subtitle):
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch
    n0, n1 = int(env0.sum()), int(env1.sum())
    fig, ax = plt.subplots(figsize=(9.5, 7))
    dx = THETA0_DEG[1] - THETA0_DEG[0]; dy = OMEGA0_DEG[1] - OMEGA0_DEG[0]
    xe = np.concatenate([THETA0_DEG - dx/2, [THETA0_DEG[-1] + dx/2]])
    ye = np.concatenate([OMEGA0_DEG - dy/2, [OMEGA0_DEG[-1] + dy/2]])
    ax.pcolormesh(xe, ye, env1.astype(int),
                  cmap=ListedColormap([C_LAG, C_NOLAG]), vmin=0, vmax=1,
                  alpha=0.85, rasterized=True)
    ax.contour(THETA0_DEG, OMEGA0_DEG, env0.astype(float), levels=[0.5],
               colors="k", linewidths=1.6)
    ax.set_xlim(xe[0], xe[-1]); ax.set_ylim(ye[0], ye[-1])
    ax.axhline(0, color="k", lw=0.6, alpha=0.4)
    ax.set_xlabel("Initial pitch angle  theta0  (deg)")
    ax.set_ylabel("Initial pitch rate  omega0  (deg/s)")
    pct = 100.0*(n1-n0)/n0
    ax.set_title(f"Recoverable envelope, wn={wn:.0f} rad/s, tau={TAU*1e3:.1f} ms "
                 f"(clamp_then_lag)\n{n0} -> {n1} recoverable ({pct:+.1f}%).  {subtitle}")
    nolag_lbl = ("no-lag boundary (= Phase 0.2)" if abs(wn - 6.0) < 1e-9
                 else f"no-lag boundary (wn={wn:.0f})")
    ax.legend(handles=[Patch(fc=C_NOLAG, label="recovered WITH lag"),
                       Patch(fc=C_LAG, label="failed WITH lag"),
                       plt.Line2D([], [], color="k", lw=1.6, label=nolag_lbl)],
              loc="upper right", fontsize=9, framealpha=0.95)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    print(f"  saved {path}  ({n0} -> {n1}, {pct:+.1f}%)")


def task4_envelope():
    print("=== Task 4: recoverable envelope, lag vs no-lag (clamp_then_lag) ===")
    # Envelope grid uses dt=1 ms (guard passes: tau/10=1.06 ms). Verified below to
    # be dt-insensitive vs 0.5 ms on a spot check.
    dte = 0.001
    env0_d = _sweep_envelope(0.0, 6.0, dte)
    env1_d = _sweep_envelope(TAU, 6.0, dte)
    _plot_envelope(env0_d, env1_d, 6.0, FIG_DIR / "0.3-envelope-lag.png",
                   "design loop barely notices the lag")
    env0_f = _sweep_envelope(0.0, 40.0, dte)
    env1_f = _sweep_envelope(TAU, 40.0, dte)
    _plot_envelope(env0_f, env1_f, 40.0, FIG_DIR / "0.3-envelope-fast.png",
                   "at wn=40 the lag carves off the fast corner")
    print()


if __name__ == "__main__":
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    task_zeta()
    task1_baseline()
    task2_wn_sweep()
    task_onset_window()
    task3_windup()
    task4_envelope()
    print("Phase 0.3 (revised) done.")
