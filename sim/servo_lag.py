"""
Phase 0.3: what a first-order servo lag does to the 1-DOF pitch loop.

The plant, controller, clamp, and anti-windup all live in pitch_1dof.py. This
file adds NOTHING to the control law -- it only turns the servo time constant
tau_servo on and off and measures the consequences. One control loop in the
repo; this is a measurement harness around it.

------------------------------------------------------------------------------
WHY A FIRST-ORDER LAG ERODES DAMPING  (the whole point of Phase 0.3)
------------------------------------------------------------------------------
The servo obeys  d(delta_servo)/dt = (delta_cmd - delta_servo)/tau. For a
command that varies slowly compared with tau, the servo's output is very nearly

    delta_servo(t) ~ delta_cmd(t) - tau * d(delta_cmd)/dt          (1)

i.e. the delivered gimbal is the commanded gimbal shifted BACK IN TIME by ~tau.
That time shift is the entire story -- "delay bad" is not an argument, THIS is:

Our PD command (theta_cmd = 0) is  delta_cmd = Kp*e - Kd*omega = -Kp*theta - Kd*omega.
Differentiate:  d(delta_cmd)/dt = -Kp*omega - Kd*alpha. Put that into (1):

    delta_servo ~ -Kp*theta - Kd*omega + tau*(Kp*omega + Kd*alpha)
                = -Kp*theta - (Kd - tau*Kp)*omega + tau*Kd*alpha      (2)

Look at the omega coefficient. Damping is the term proportional to -omega; it is
the only thing removing energy from the oscillation. The lag has REPLACED the
design damping gain Kd with an EFFECTIVE damping gain

    Kd_eff = Kd - tau*Kp.                                            (3)

Part of the proportional gain has been fed back with the WRONG timing -- delayed
by tau it now acts like NEGATIVE damping and eats into Kd. The angle correction
arrives late, so instead of opposing the rate at the right instant it opposes it
a moment too late, adding energy on the way back. That is the phase argument:
a lag turns a fraction (tau*Kp worth) of your spring into an anti-damper.

Now substitute the pole-placement gains Kp = wn^2/k, Kd = 2*zeta*wn/k:

    Kd_eff = (2*zeta*wn - tau*wn^2) / k.

The medicine (2*zeta*wn) grows LINEARLY with loop speed; the poison (tau*wn^2)
grows QUADRATICALLY. They cross -- all damping gone -- at

    wn_crit = 2*zeta / tau.                                         (4)

This is not just the approximation talking: the exact closed loop (plant + servo)
is third order,  tau*s^3 + s^2 + 2*zeta*wn*s + wn^2 = 0, and its Routh-Hurwitz
condition is exactly  2*zeta*wn > tau*wn^2, i.e. wn < 2*zeta/tau. Same number.

Consequences we should SEE, and the predictions we're testing:
  * Slow loop (wn=6): tau*wn = 0.064, damping erosion 100*tau*Kp/Kd = 100*tau*wn/(2*zeta)
    = ~4.5%. Invisible. -> the theta0=10 baseline should "barely notice." (Task 1)
  * Fast loop: as wn climbs toward wn_crit = 2*0.7/0.0106 ~ 132 rad/s, Kd_eff -> 0
    and the loop rings ever longer, then sustains an oscillation. (Task 2)
"""

import dataclasses
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from pitch_1dof import Scenario, simulate, metrics, k

# recoverable_envelope owns the grid + the single classify() implementation;
# reuse them so the 0.3 envelope is scored by identical criteria to the 0.2 one.
from recoverable_envelope import (
    THETA0_DEG, OMEGA0_DEG, BASE as ENV_BASE, classify,
)

REPO_ROOT = Path(__file__).resolve().parent.parent
FIG_DIR = REPO_ROOT / "TVC_Rocket_Notes" / "figures"

# Actuator under test: 15 Hz hobby servo.
TAU = 0.0106
ZETA = 0.7
WN_CRIT = 2 * ZETA / TAU          # linear-theory damping-death frequency, eq (4)

# Validated CVD-safe categorical pair (see dataviz validator): reference vs lag.
C_NOLAG = "#3D71C9"   # blue  -- tau = 0 (Phase 0.2 reference)
C_LAG = "#C96A28"     # orange-- tau = 10.6 ms (Phase 0.3)
C_LIMIT = "#B23B3B"   # red-ish for the +/-5 deg clamp lines


def _pair(base):
    """(no-lag, lag) runs of the same Scenario, as (scn, hist, metrics) tuples."""
    out = []
    for tau in (0.0, TAU):
        s = dataclasses.replace(base, tau_servo=tau)
        h = simulate(s)
        out.append((s, h, metrics(s, h)))
    return out


# ===========================================================================
# TASK 1 -- baseline comparison: theta0=10, wn=6, with vs without lag.
# ===========================================================================
def task1_baseline():
    base = Scenario(name="baseline", theta0_deg=10.0, wn=6.0, zeta=ZETA, Ki=0.0)
    (s0, h0, m0), (s1, h1, m1) = _pair(base)

    # Quantify the "small degradation" claim.
    Kp = base.wn**2 / k
    Kd = 2 * base.zeta * base.wn / k
    erosion = 100.0 * (TAU * Kp) / Kd     # = 100*tau*wn/(2*zeta)
    print("=== Task 1: baseline theta0=10, wn=6 (lag vs no-lag) ===")
    print(f"  predicted damping erosion Kd_eff/Kd: -{erosion:.1f}%  "
          f"(Kd_eff = {Kd - TAU*Kp:.4f} vs Kd = {Kd:.4f})")
    for lbl, m in [("no-lag", m0), ("lag   ", m1)]:
        print(f"  {lbl}: overshoot {m['overshoot']:+.3f} deg | "
              f"settle(|th|<0.5) {m['t_settle']:.3f} s | "
              f"peak cmd {m['peak_cmd']:.2f} deg")
    d_over = m1["overshoot"] - m0["overshoot"]
    d_set = m1["t_settle"] - m0["t_settle"]
    print(f"  delta: overshoot {d_over:+.3f} deg, settling {d_set:+.3f} s "
          f"-> degradation is {'negligible' if abs(d_over) < 0.05 else 'visible'}\n")

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    t0, t1 = h0["t"], h1["t"]

    # Panel 1: attitude.
    ax1.plot(t0, np.rad2deg(h0["theta"]), color=C_NOLAG, lw=1.8,
             label=f"no lag (tau=0):  overshoot {m0['overshoot']:+.2f} deg, "
                   f"settle {m0['t_settle']:.2f} s")
    ax1.plot(t1, np.rad2deg(h1["theta"]), color=C_LAG, lw=1.8,
             label=f"lag (tau={TAU*1e3:.1f} ms):  overshoot {m1['overshoot']:+.2f} deg, "
                   f"settle {m1['t_settle']:.2f} s")
    ax1.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax1.set_ylabel("Pitch angle  theta  (deg)")
    ax1.set_title("Phase 0.3 baseline: servo lag is nearly invisible at wn = 6 "
                  f"(damping erosion only -{erosion:.0f}%)")
    ax1.legend(fontsize=9, loc="upper right")
    ax1.grid(alpha=0.3)

    # Panel 2: gimbal. no-lag: single delivered line. lag: command (dashed) vs
    # servo (solid), so the ~tau time-shift of eq (1) is literally visible.
    ax2.plot(t0, np.rad2deg(h0["delta_act"]), color=C_NOLAG, lw=1.8,
             label="no lag: delivered = commanded")
    ax2.plot(t1, np.rad2deg(h1["delta_cmd"]), color=C_LAG, lw=1.0, ls="--",
             label="lag: commanded")
    ax2.plot(t1, np.rad2deg(h1["delta_act"]), color=C_LAG, lw=1.8,
             label="lag: delivered by servo (trails command by ~tau)")
    ax2.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax2.set_ylabel("Gimbal  delta  (deg)")
    ax2.legend(fontsize=9, loc="upper right")
    ax2.grid(alpha=0.3)

    # Panel 3: integrator -- idle here (PD, Ki=0). Kept "as usual" and annotated,
    # because its flatness is the POINT: nothing saturates and the integrator is
    # off, so every bit of the (tiny) degradation above is the lag's phase effect
    # alone -- not windup, not clipping.
    ax3.plot(t0, np.rad2deg(h0["i_term"]), color=C_NOLAG, lw=1.6)
    ax3.plot(t1, np.rad2deg(h1["i_term"]), color=C_LAG, lw=1.6)
    ax3.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax3.set_ylim(-1, 1)
    ax3.text(0.5 * t1[-1], 0.45,
             "Ki = 0 (pure PD): integrator idle.\n"
             "All degradation above is the lag's phase shift, not windup.",
             fontsize=9, ha="center",
             bbox=dict(boxstyle="round", fc="white", ec="0.7"))
    ax3.set_ylabel("Integrator term\n(deg of gimbal)")
    ax3.set_xlabel("Time (s)")
    ax3.grid(alpha=0.3)

    fig.tight_layout()
    path = FIG_DIR / "0.3-baseline-lag.png"
    fig.savefig(path, dpi=150)
    print(f"  saved {path}\n")


# ===========================================================================
# TASK 2 -- wn sweep at fixed tau: where does the loop destabilize?
# ===========================================================================
def task2_wn_sweep():
    wns = np.arange(4.0, 165.0, 2.0)
    t_end = 10.0                     # long enough to tell "slow decay" from "limit cycle"
    late_mask_from = 7.0             # measure sustained oscillation in the tail

    rows = {"wn": wns}
    for tag, tau in [("nolag", 0.0), ("lag", TAU)]:
        overshoot = np.zeros_like(wns)
        t_settle = np.zeros_like(wns)
        p2p_late = np.zeros_like(wns)   # tail peak-to-peak: 0 => settled, >0 => ringing
        for i, wn in enumerate(wns):
            s = Scenario(name="sweep", theta0_deg=10.0, wn=float(wn), zeta=ZETA,
                         Ki=0.0, tau_servo=tau, t_end=t_end)
            h = simulate(s)
            m = metrics(s, h)
            overshoot[i] = m["overshoot"]
            t_settle[i] = m["t_settle"]
            th = np.rad2deg(h["theta"])
            tail = th[h["t"] > late_mask_from]
            p2p_late[i] = tail.max() - tail.min()
        rows[f"{tag}_overshoot"] = overshoot
        rows[f"{tag}_tsettle"] = t_settle
        rows[f"{tag}_p2p"] = p2p_late

    # Empirical destabilization = first wn whose tail still oscillates (>0.5 deg p2p).
    unstable = rows["lag_p2p"] > 0.5
    wn_emp = wns[unstable][0] if unstable.any() else np.nan
    print("=== Task 2: wn sweep at tau = 10.6 ms ===")
    print(f"  linear-theory damping-death  wn_crit = 2*zeta/tau = {WN_CRIT:.1f} rad/s "
          f"({WN_CRIT/(2*np.pi):.1f} Hz)")
    print(f"  simulated onset of sustained oscillation (tail p2p > 0.5 deg): "
          f"wn ~ {wn_emp:.0f} rad/s")
    # A practical ceiling: keep damping erosion under 30% (Kd_eff >= 0.7 Kd).
    wn_practical = 0.3 * 2 * ZETA / TAU
    print(f"  practical ceiling (<30% damping erosion): wn <~ {wn_practical:.0f} rad/s\n")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 9), sharex=True)

    ax1.plot(wns, rows["nolag_overshoot"], color=C_NOLAG, lw=1.8,
             label="no lag (tau = 0)")
    ax1.plot(wns, rows["lag_overshoot"], color=C_LAG, lw=1.8,
             label=f"lag (tau = {TAU*1e3:.1f} ms)")
    ax1.set_ylabel("Overshoot past target (deg)")
    ax1.set_title("Servo lag sets a hard ceiling on loop speed "
                  "(theta0 = 10 deg step)")
    ax1.legend(fontsize=9, loc="upper left")
    ax1.grid(alpha=0.3)

    ax2.plot(wns, rows["nolag_tsettle"], color=C_NOLAG, lw=1.8,
             label="no lag (tau = 0)")
    ax2.plot(wns, rows["lag_tsettle"], color=C_LAG, lw=1.8,
             label=f"lag (tau = {TAU*1e3:.1f} ms)")
    ax2.axhline(t_end, color="k", lw=0.8, ls=":", alpha=0.7)
    ax2.text(wns[-1], t_end * 0.955, "never settles within run  ",
             fontsize=8, color="k", ha="right", va="top")
    ax2.set_ylabel("Settling time  |theta|<0.5 deg  (s)")
    ax2.set_xlabel("Design natural frequency  wn  (rad/s)")
    ax2.legend(fontsize=9, loc="center left")
    ax2.grid(alpha=0.3)

    for ax in (ax1, ax2):
        ax.axvline(WN_CRIT, color="k", lw=1.2, ls="--", alpha=0.8)
        ax.axvspan(wn_emp, wns[-1], color=C_LAG, alpha=0.08)
    ax1.text(WN_CRIT - 3, ax1.get_ylim()[1] * 0.42,
             f"linear damping death\nwn_crit = 2*zeta/tau = {WN_CRIT:.0f} rad/s  ",
             fontsize=8.5, color="k", va="top", ha="right")
    ax2.annotate(f"sim: sustained\nlimit cycle\nfrom wn ~ {wn_emp:.0f}",
                 xy=(wn_emp, t_end * 0.5), xytext=(wn_emp - 55, t_end * 0.5),
                 fontsize=8.5, color=C_LAG, va="center",
                 arrowprops=dict(arrowstyle="->", color=C_LAG, lw=1.0))

    fig.tight_layout()
    path = FIG_DIR / "0.3-wn-sweep.png"
    fig.savefig(path, dpi=150)
    print(f"  saved {path}\n")
    return wn_emp


# ===========================================================================
# TASK 3 -- does lag worsen windup at a MODERATE attitude (theta0=30, bias on)?
# ===========================================================================
def task3_windup():
    print("=== Task 3: windup at theta0=30, +0.2 N*m bias, Ki=0.3 ===")
    print("  (time the servo is PHYSICALLY pinned at the +/-5 deg stop)")
    results = {}
    for aw in ("none", "conditional"):
        base = Scenario(name=f"windup-{aw}", theta0_deg=30.0, Ki=0.3,
                        bias_torque=0.2, antiwindup=aw, t_end=5.0)
        (s0, h0, m0), (s1, h1, m1) = _pair(base)
        results[aw] = (h0, m0, h1, m1)
        d_sat = m1["sat_time"] - m0["sat_time"]
        print(f"  antiwindup={aw:12s} sat_time  no-lag {m0['sat_time']*1e3:5.1f} ms"
              f"  ->  lag {m1['sat_time']*1e3:5.1f} ms  ({d_sat*1e3:+.1f} ms, "
              f"{100*d_sat/max(m0['sat_time'],1e-9):+.0f}%)")
        print(f"                             overshoot no-lag {m0['overshoot']:+.2f} deg"
              f"  ->  lag {m1['overshoot']:+.2f} deg")
    print()

    # Plot the realistic config (conditional anti-windup): theta / gimbal with
    # the pinned intervals shaded / integrator, no-lag vs lag.
    h0, m0, h1, m1 = results["conditional"]
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 10), sharex=True)

    ax1.plot(h0["t"], np.rad2deg(h0["theta"]), color=C_NOLAG, lw=1.8, label="no lag")
    ax1.plot(h1["t"], np.rad2deg(h1["theta"]), color=C_LAG, lw=1.8, label="lag")
    ax1.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax1.set_ylabel("Pitch  theta  (deg)")
    ax1.set_title("Windup at theta0 = 30 deg (bias 0.2 N*m, conditional anti-windup): "
                  "lag only slightly extends time-at-stop")
    ax1.legend(fontsize=9, loc="upper right")
    ax1.grid(alpha=0.3)

    # Shade where the servo is pinned (delta_servo != delta_act) for each run.
    def _shade_pinned(ax, h, color):
        pinned = h["delta_servo"] != h["delta_act"]
        ax.fill_between(h["t"], -5, 5, where=pinned, color=color, alpha=0.12,
                        step="mid", lw=0)

    ax2.plot(h0["t"], np.rad2deg(h0["delta_act"]), color=C_NOLAG, lw=1.8,
             label=f"no lag: pinned {m0['sat_time']*1e3:.0f} ms")
    ax2.plot(h1["t"], np.rad2deg(h1["delta_cmd"]), color=C_LAG, lw=0.9, ls="--")
    ax2.plot(h1["t"], np.rad2deg(h1["delta_act"]), color=C_LAG, lw=1.8,
             label=f"lag: pinned {m1['sat_time']*1e3:.0f} ms")
    _shade_pinned(ax2, h1, C_LAG)
    for s in (5.0, -5.0):
        ax2.axhline(s, color=C_LIMIT, lw=0.8, ls="--", alpha=0.6)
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
# TASK 4 -- recoverable envelope, tau=0 vs tau=10.6 ms, overlaid.
# ===========================================================================
def _sweep_envelope(tau, wn):
    """Same grid and classify() as recoverable_envelope, but with a chosen tau/wn."""
    recovered = np.zeros((len(OMEGA0_DEG), len(THETA0_DEG)), dtype=bool)
    for j, th0 in enumerate(THETA0_DEG):
        for i, om0 in enumerate(OMEGA0_DEG):
            scn = dataclasses.replace(ENV_BASE, theta0_deg=th0, omega0_deg=om0,
                                      wn=wn, tau_servo=tau)
            recovered[i, j] = classify(simulate(scn), scn.dt)
        print(f"\r  wn={wn:4.0f} tau={tau*1e3:4.1f} ms  theta0={th0:4.0f} "
              f"({j+1}/{len(THETA0_DEG)})", end="", flush=True)
    print()
    return recovered


def _plot_envelope_overlay(env0, env1, wn, path, subtitle):
    """Fill = lag envelope; black contour = no-lag (0.2) boundary. The carved-off
    band between them is the envelope the servo lag cost us."""
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch

    n0, n1 = int(env0.sum()), int(env1.sum())
    C_REC, C_FAIL = C_NOLAG, C_LAG

    fig, ax = plt.subplots(figsize=(9.5, 7))
    dx = THETA0_DEG[1] - THETA0_DEG[0]
    dy = OMEGA0_DEG[1] - OMEGA0_DEG[0]
    xe = np.concatenate([THETA0_DEG - dx / 2, [THETA0_DEG[-1] + dx / 2]])
    ye = np.concatenate([OMEGA0_DEG - dy / 2, [OMEGA0_DEG[-1] + dy / 2]])
    ax.pcolormesh(xe, ye, env1.astype(int),
                  cmap=ListedColormap([C_FAIL, C_REC]),
                  vmin=0, vmax=1, alpha=0.85, rasterized=True)
    ax.contour(THETA0_DEG, OMEGA0_DEG, env0.astype(float), levels=[0.5],
               colors="k", linewidths=1.6)
    ax.set_xlim(xe[0], xe[-1])
    ax.set_ylim(ye[0], ye[-1])
    ax.axhline(0, color="k", lw=0.6, alpha=0.4)
    ax.set_xlabel("Initial pitch angle  theta0  (deg)")
    ax.set_ylabel("Initial pitch rate  omega0  (deg/s)")
    pct = 100.0 * (n1 - n0) / n0
    ax.set_title(f"Recoverable envelope under servo lag, wn = {wn:.0f} rad/s "
                 f"(tau = {TAU*1e3:.1f} ms)\n"
                 f"{n0} -> {n1} recoverable ({pct:+.1f}%).  {subtitle}")
    ax.legend(handles=[Patch(fc=C_REC, label="recovered WITH lag"),
                       Patch(fc=C_FAIL, label="failed WITH lag"),
                       plt.Line2D([], [], color="k", lw=1.6,
                                  label="no-lag (0.2) boundary")],
              loc="upper right", fontsize=9, framealpha=0.95)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    print(f"  saved {path}  (recoverable {n0} -> {n1}, {pct:+.1f}%)")


def task4_envelope():
    print("=== Task 4: recoverable envelope, lag vs no-lag ===")

    # (a) Design loop, wn = 6. Expectation was visible shrinkage; the honest
    #     result is almost none -- the loop is 22x slower than wn_crit, and the
    #     envelope is saturation-limited (the 10 ms servo is lost against the
    #     hundreds-of-ms bang-bang arcs). We SHOW that null result.
    env0_d = _sweep_envelope(0.0, 6.0)
    env1_d = _sweep_envelope(TAU, 6.0)
    _plot_envelope_overlay(
        env0_d, env1_d, 6.0, FIG_DIR / "0.3-envelope-lag.png",
        "design loop barely notices the lag")

    # (b) Push to the practical ceiling wn = 40 (Task 2). NOW the lag carves a
    #     real band off the high-rate corner: the same phase-lag damping loss,
    #     finally fast enough to matter to recoverability.
    env0_f = _sweep_envelope(0.0, 40.0)
    env1_f = _sweep_envelope(TAU, 40.0)
    _plot_envelope_overlay(
        env0_f, env1_f, 40.0, FIG_DIR / "0.3-envelope-fast.png",
        "at the loop-speed ceiling the lag carves off the fast corner")
    print()


if __name__ == "__main__":
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    task1_baseline()
    task2_wn_sweep()
    task3_windup()
    task4_envelope()
    print("Phase 0.3 done.")
