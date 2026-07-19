"""
1-DOF (pitch-only) TVC rocket simulation with PID attitude control.

Phase 0.2: gimbal saturation (+/-5 deg) and integrator anti-windup.

Plant:   I * theta_ddot = T * L * sin(delta) + tau_bias
State:   theta (pitch angle, rad), omega (pitch rate, rad/s)
Input:   delta (gimbal angle, rad) -- positive delta DEFINED as producing
         positive pitch torque. On real hardware this sign must be verified:
         a reversed servo turns negative feedback into divergence.

Still idealized: no sensor noise, no servo lag, no thrust curve.
What this file adds over Phase 0.1: a hard actuator limit and the machinery
to keep the integrator honest when we hit it.

Two gimbal signals are logged separately:
  delta_cmd -- what the controller ASKED for
  delta_act -- what the actuator could actually DELIVER (clamped to +/-limit)
When those two diverge, the actuator is saturated and the feedback loop is,
for that instant, effectively open.
"""

from dataclasses import dataclass, field
import numpy as np
import matplotlib
matplotlib.use("Agg")   # headless: we savefig, we don't pop a window
import matplotlib.pyplot as plt

# ---------------- Physical parameters (unchanged from Phase 0.1) ----------------
m = 0.8        # rocket mass, kg (only used for the inertia estimate)
length = 0.7   # rocket length, m
I = m * length**2 / 12   # slender-rod inertia about CG, kg*m^2  (~0.0327)
L = 0.3        # moment arm: CG -> gimbal pivot, m
T = 15.0       # thrust, N (constant for now; ~Estes F15 average)

k = T * L / I  # control effectiveness: rad/s^2 of ang. accel per rad of gimbal
print(f"Inertia I = {I:.4f} kg*m^2")
print(f"Control effectiveness k = T*L/I = {k:.1f} (rad/s^2)/rad\n")


def gains_from_pole_placement(wn, zeta):
    """PD gains that place the closed-loop poles.

    Closed loop (P + D, no I, small-angle sin(delta)~delta):
        theta_dd + k*Kd*theta_d + k*Kp*theta = 0
    Match to the canonical 2nd-order form:
        theta_dd + 2*zeta*wn*theta_d + wn^2*theta = 0
    =>  Kp = wn^2 / k,   Kd = 2*zeta*wn / k

    IMPORTANT (Phase 0.2 lesson): this identity is only valid while the
    actuator is LINEAR. The moment delta_cmd hits the +/-5 deg clamp, the
    real control torque stops tracking (Kp*e + Kd*(-omega)); it flat-lines at
    T*L*sin(delta_limit). During that interval the poles above describe
    nothing that is actually happening.
    """
    Kp = wn**2 / k
    Kd = 2 * zeta * wn / k
    return Kp, Kd


# ---------------- Scenario configuration ----------------
@dataclass
class Scenario:
    """One named test case. Everything that defines a run lives here."""
    name: str
    theta0_deg: float = 10.0        # initial pitch error (the "disturbance")
    omega0_deg: float = 0.0         # initial pitch RATE, deg/s
    theta_cmd_deg: float = 0.0      # commanded (target) pitch
    wn: float = 6.0                 # design natural frequency, rad/s
    zeta: float = 0.7               # design damping ratio
    Ki: float = 0.0                 # integral gain (0 => pure PD)
    bias_torque: float = 0.0        # constant disturbance torque, N*m
    gimbal_limit_deg: float = 5.0   # hard actuator limit, +/- deg
    antiwindup: str = "none"        # "none" | "conditional" | "back_calc"
    Tt: float = 0.1                 # back-calc tracking time constant, s
    t_end: float = 3.0
    dt: float = 0.001


def simulate(scn: Scenario):
    """Integrate the closed loop for one Scenario.

    Returns a dict of history arrays so plotting/diagnostics stay decoupled
    from the loop. Integrator: semi-implicit Euler (advance omega, then theta).

    Integral convention (Phase 0.2): we accumulate the integral *term already
    multiplied by Ki* (units: rad of gimbal), not the bare integral of error.
    This is algebraically identical to the old `Ki * (sum e*dt)` when Ki is
    constant, but it makes the anti-windup terms below dimensionally clean --
    everything the anti-windup logic touches is in radians of gimbal.
    """
    Kp, Kd = gains_from_pole_placement(scn.wn, scn.zeta)
    lim = np.deg2rad(scn.gimbal_limit_deg)

    n = int(scn.t_end / scn.dt)
    hist = {key: np.zeros(n) for key in
            ("t", "theta", "omega", "delta_cmd", "delta_act", "i_term")}

    theta = np.deg2rad(scn.theta0_deg)
    omega = np.deg2rad(scn.omega0_deg)
    theta_cmd = np.deg2rad(scn.theta_cmd_deg)
    i_term = 0.0   # integral contribution to gimbal, rad (Ki folded in)

    for i in range(n):
        # ----- Controller (PID) -----
        e = theta_cmd - theta
        # Derivative feedback from MEASURED rate omega, never d/dt of theta.
        # d(e)/dt = -omega because theta_cmd is constant here.
        delta_cmd = Kp * e + i_term + Kd * (-omega)

        # ----- Actuator saturation -----
        delta_act = np.clip(delta_cmd, -lim, lim)
        saturated = delta_cmd != delta_act

        # ----- Integrator update (this is where anti-windup lives) -----
        # Without care, i_term keeps integrating Ki*e while we're pinned at the
        # limit -- but extra i_term does NOTHING (delta is already clipped), so
        # it just piles up and must be "unwound" later, causing overshoot.
        if scn.antiwindup == "none":
            i_term += scn.Ki * e * scn.dt

        elif scn.antiwindup == "conditional":
            # "Conditional integration" / clamping: only integrate when doing
            # so does NOT push us further into saturation. If we're saturated
            # AND the error would drive delta_cmd even harder against the same
            # limit (sign(e) == sign(delta_cmd)), we FREEZE the integrator.
            pushing_deeper = saturated and (np.sign(e) == np.sign(delta_cmd))
            if not pushing_deeper:
                i_term += scn.Ki * e * scn.dt

        elif scn.antiwindup == "back_calc":
            # Back-calculation: always integrate, but bleed the integrator
            # toward whatever value keeps delta_cmd at the limit, at rate
            # (1/Tt) * (delta_act - delta_cmd). When unsaturated the correction
            # is zero (delta_act == delta_cmd); when saturated it opposes the
            # windup. Tt is a tuning knob -- that's the cost of this method.
            i_term += (scn.Ki * e + (delta_act - delta_cmd) / scn.Tt) * scn.dt

        else:
            raise ValueError(f"unknown antiwindup mode: {scn.antiwindup!r}")

        # ----- Plant dynamics (uses the DELIVERED gimbal, not the command) -----
        torque = T * L * np.sin(delta_act) + scn.bias_torque
        alpha = torque / I

        # Semi-implicit Euler: update rate, then angle.
        omega += alpha * scn.dt
        theta += omega * scn.dt

        hist["t"][i] = i * scn.dt
        hist["theta"][i] = theta
        hist["omega"][i] = omega
        hist["delta_cmd"][i] = delta_cmd
        hist["delta_act"][i] = delta_act
        hist["i_term"][i] = i_term

    return hist


def summarize(scn: Scenario, h):
    """One-line diagnostic: clipping, overshoot past target, and settling.

    'overshoot' = worst excursion to the OPPOSITE side of the target from where
    we started. For a positive theta0 recovering to 0 that is the most-negative
    theta reached -- this, not peak|theta| (which is just the initial condition),
    is what reveals integrator windup.
    """
    lim = scn.gimbal_limit_deg
    cmd_deg = np.rad2deg(h["delta_cmd"])
    theta_deg = np.rad2deg(h["theta"])
    clipped = np.abs(cmd_deg) > lim + 1e-9
    peak_cmd = np.abs(cmd_deg).max()

    start_sign = np.sign(scn.theta0_deg) or 1.0
    overshoot = -start_sign * (start_sign * theta_deg).min()   # signed, opposite side
    settle_idx = np.where(np.abs(theta_deg) > 0.5)[0]
    t_settle = h["t"][settle_idx[-1]] if len(settle_idx) else 0.0

    if clipped.any():
        t_clip = h["t"][np.argmax(clipped)]
        clip_str = f"CLIPS at t={t_clip:.3f}s ({100.0*clipped.mean():.0f}% of run)"
    else:
        clip_str = "no clipping"
    print(f"  [{scn.name}]")
    print(f"     peak cmd = {peak_cmd:5.2f} deg | {clip_str}")
    print(f"     overshoot past target = {overshoot:+.2f} deg | "
          f"settled (|theta|<0.5) by {t_settle:.2f}s")


# ---------------- Scenario library ----------------
# Group A: does the +/-5 deg clamp matter? Provoke it.
BASELINE_PD_10 = Scenario(
    name="PD baseline, theta0=10 (regression)",
    theta0_deg=10.0, Ki=0.0)                         # peak cmd 2.61 deg -> never clips
PD_30 = Scenario(
    name="PD, theta0=30 (saturates)",
    theta0_deg=30.0, Ki=0.0)                         # peak cmd 7.84 deg -> clips
HIGHGAIN_10 = Scenario(
    name="High-gain wn=12, theta0=10 (saturates)",
    theta0_deg=10.0, wn=12.0, Ki=0.0)                # peak cmd 10.45 deg -> clips hard

# Group B: integrator windup vs anti-windup.
# theta0=30 saturates the actuator on the way down, and a 0.2 N*m bias means
# the integrator has real work to do (steady-state delta ~ -2.55 deg). Without
# anti-windup it over-integrates during the saturated approach and overshoots.
WINDUP_NONE = Scenario(
    name="PID+bias, theta0=30, NO anti-windup",
    theta0_deg=30.0, Ki=0.3, bias_torque=0.2, antiwindup="none", t_end=5.0)
WINDUP_COND = Scenario(
    name="PID+bias, theta0=30, conditional anti-windup",
    theta0_deg=30.0, Ki=0.3, bias_torque=0.2, antiwindup="conditional", t_end=5.0)
WINDUP_BACKCALC = Scenario(
    name="PID+bias, theta0=30, back-calculation anti-windup",
    theta0_deg=30.0, Ki=0.3, bias_torque=0.2, antiwindup="back_calc", t_end=5.0)

# Windup severity scales with how LONG the actuator stays pinned. At theta0=30
# it saturates for only ~150 ms, so the excess overshoot is a modest ~1 deg.
# Push theta0 to 60 (saturated far longer) and the same mechanism becomes
# dangerous -- this is where anti-windup stops being cosmetic.
WINDUP_BAD_NONE = Scenario(
    name="PID+bias, theta0=60, NO anti-windup",
    theta0_deg=60.0, Ki=0.3, bias_torque=0.2, antiwindup="none", t_end=6.0)
WINDUP_BAD_COND = Scenario(
    name="PID+bias, theta0=60, conditional anti-windup",
    theta0_deg=60.0, Ki=0.3, bias_torque=0.2, antiwindup="conditional", t_end=6.0)


# ---------------- Plot helpers ----------------
def _mark_limit(ax, lim):
    for s in (+lim, -lim):
        ax.axhline(s, color="r", lw=0.8, ls="--", alpha=0.6)


def plot_saturation(scns, hists, path):
    """Group A: theta on top; commanded (dashed) vs delivered (solid) gimbal below."""
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8), sharex=True)
    colors = plt.cm.viridis(np.linspace(0.15, 0.8, len(scns)))
    for scn, h, c in zip(scns, hists, colors):
        ax1.plot(h["t"], np.rad2deg(h["theta"]), color=c, lw=1.7, label=scn.name)
        ax2.plot(h["t"], np.rad2deg(h["delta_cmd"]), color=c, lw=1.0, ls="--")
        ax2.plot(h["t"], np.rad2deg(h["delta_act"]), color=c, lw=1.8)

    ax1.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax1.set_ylabel("Pitch angle  theta  (deg)")
    ax1.set_title("Gimbal saturation: commanded (dashed) vs delivered (solid)")
    ax1.legend(fontsize=9)
    ax1.grid(alpha=0.3)

    ax2.axhline(0, color="k", lw=0.6, alpha=0.5)
    _mark_limit(ax2, 5.0)
    ax2.text(ax2.get_xlim()[1]*0.55, 5.3, "+/-5 deg gimbal limit (enforced)",
             color="r", fontsize=8)
    ax2.set_ylabel("Gimbal  delta  (deg)")
    ax2.set_xlabel("Time (s)")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    print(f"  saved {path}")


def plot_windup(scns, hists, path, title):
    """Group B: theta / gimbal / integrator term, before vs after anti-windup."""
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    colors = ["#c0392b", "#2471a3", "#1e8449"]
    for scn, h, c in zip(scns, hists, colors):
        ax1.plot(h["t"], np.rad2deg(h["theta"]), color=c, lw=1.7, label=scn.name)
        ax2.plot(h["t"], np.rad2deg(h["delta_cmd"]), color=c, lw=1.0, ls="--")
        ax2.plot(h["t"], np.rad2deg(h["delta_act"]), color=c, lw=1.8)
        ax3.plot(h["t"], np.rad2deg(h["i_term"]), color=c, lw=1.6)

    ax1.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax1.set_ylabel("Pitch  theta  (deg)")
    ax1.set_title(title)
    ax1.legend(fontsize=9)
    ax1.grid(alpha=0.3)

    ax2.axhline(0, color="k", lw=0.6, alpha=0.5)
    _mark_limit(ax2, 5.0)
    ax2.set_ylabel("Gimbal  delta  (deg)\ncmd dashed / act solid")
    ax2.grid(alpha=0.3)

    ax3.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax3.set_ylabel("Integrator term\n(deg of gimbal)")
    ax3.set_xlabel("Time (s)")
    ax3.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    print(f"  saved {path}")


# ---------------- Run everything ----------------
if __name__ == "__main__":
    print("=== Group A: does the +/-5 deg clamp matter? ===")
    groupA = [BASELINE_PD_10, PD_30, HIGHGAIN_10]
    histsA = [simulate(s) for s in groupA]
    for s, h in zip(groupA, histsA):
        summarize(s, h)
    plot_saturation(groupA, histsA, "figures/phase02_saturation.png")

    # --- Regression guard: the theta0=10 PD baseline must be untouched. ---
    hb = histsA[0]
    peak_cmd_deg = np.rad2deg(np.abs(hb["delta_cmd"]).max())
    assert np.allclose(hb["delta_cmd"], hb["delta_act"]), \
        "REGRESSION: baseline should never saturate"
    assert abs(peak_cmd_deg - 2.6133) < 1e-3, \
        f"REGRESSION: baseline peak cmd changed ({peak_cmd_deg:.4f} deg)"
    assert abs(np.rad2deg(hb["theta"][-1])) < 1e-3, \
        "REGRESSION: baseline should settle to ~0"
    print("  [regression OK] baseline theta0=10 PD result unchanged\n")

    print("=== Group B: integrator windup vs anti-windup (theta0=30, as requested) ===")
    groupB = [WINDUP_NONE, WINDUP_COND, WINDUP_BACKCALC]
    histsB = [simulate(s) for s in groupB]
    for s, h in zip(groupB, histsB):
        summarize(s, h)
    plot_windup(groupB, histsB, "figures/phase02_windup.png",
                "Integrator windup vs anti-windup (theta0=30, +0.2 N*m bias, Ki=0.3)")

    print("\n=== Group B': same mechanism, theta0=60 (windup turns dangerous) ===")
    groupBb = [WINDUP_BAD_NONE, WINDUP_BAD_COND]
    histsBb = [simulate(s) for s in groupBb]
    for s, h in zip(groupBb, histsBb):
        summarize(s, h)
    plot_windup(groupBb, histsBb, "figures/phase02_windup_severe.png",
                "Windup turns dangerous (theta0=60, +0.2 N*m bias, Ki=0.3)")
    print("\nDone.")
