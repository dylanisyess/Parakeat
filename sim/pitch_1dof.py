"""
1-DOF (pitch-only) TVC rocket simulation with PID attitude control.

Phase 0.2: gimbal saturation (+/-5 deg) and integrator anti-windup.
Phase 0.3: first-order servo lag between controller and clamp.

Plant:   I * theta_ddot = T * L * sin(delta) + tau_bias
State:   theta (pitch angle, rad), omega (pitch rate, rad/s)
Input:   delta (gimbal angle, rad) -- positive delta DEFINED as producing
         positive pitch torque. On real hardware this sign must be verified:
         a reversed servo turns negative feedback into divergence.

Still idealized: no sensor noise, no thrust curve.

Signal chain (Phase 0.3), default order = clamp_then_lag (firmware limit):
  delta_cmd (=delta_raw) -- raw controller output this tick
  delta_clamped          -- firmware output limit applied (+/-limit)
  delta_servo            -- servo position, first-order lag toward delta_clamped:
                            d(delta_servo)/dt = (delta_clamped - delta_servo)/tau
  delta_act              -- delivered to airframe (= delta_servo; a mechanical
                            stop clip that is a no-op in this ordering)

What a first-order lag does to damping (Phase 0.3 -- corrected, and NOT the
one-line "delay erodes damping" story a first pass suggests):
for commands slow vs tau, delta_servo ~ delta_cmd - tau*d(delta_cmd)/dt, i.e.
the delivered gimbal is the command shifted BACK in time by ~tau. With
delta_cmd = -Kp*theta - Kd*omega (theta_cmd=0) that shift produces THREE terms:
    delta ~ -Kp*theta - (Kd - tau*Kp)*omega + tau*Kd*alpha
  1) -Kp*theta                : the spring, unchanged.
  2) -(Kd - tau*Kp)*omega      : delayed P acts as NEGATIVE damping -> erosion.
  3) +tau*Kd*alpha (alpha=thddot): proportional to angular ACCEL, so it moves to
     the LHS as a REDUCED EFFECTIVE INERTIA. Lower inertia with the same gains
     RAISES both wn and zeta, partly cancelling (2).
Net, to first order in wn*tau, the two effects combine to
    zeta_eff ~ zeta + wn*tau*(zeta^2 - 1/2).
The sign flips at zeta = 1/sqrt(2) ~ 0.707: BELOW it lag erodes damping, ABOVE
it lag IMPROVES damping. Our design zeta = 0.7 sits essentially on that null --
which is the real reason the baseline barely moved (NOT "the erosion happened to
be small"). This first-order formula is good only for wn*tau << 1 (wn <~ 15 at
tau=10.6 ms); past that use exact cubic roots (see sim/servo_analysis.py).

The hard stability edge is exact, though: the plant+servo loop is 3rd order,
tau*s^3 + s^2 + 2*zeta*wn*s + wn^2 = 0, and Routh-Hurwitz gives 2*zeta*wn >
tau*wn^2, i.e. instability at wn_crit = 2*zeta/tau (~132 rad/s here). The naive
"Kd_eff = Kd - tau*Kp hits zero" argument lands on the same wn_crit by luck --
its endpoint is right but its degradation curve on the way there is wrong.
"""

from dataclasses import dataclass, field
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")   # headless: we savefig, we don't pop a window
import matplotlib.pyplot as plt

REPO_ROOT = Path(__file__).resolve().parent.parent
# Throwaway regression plots go to gitignored out/ (per CLAUDE.md). The curated
# Phase-0.2 copies already live in TVC_Rocket_Notes/figures/ and are untouched.
OUT_DIR = REPO_ROOT / "out"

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
    # Initial SERVO POSITION, deg. Default 0 = gimbal centred at t=0, which is
    # every prior scenario's behaviour. Needed only to carry the full state
    # (theta, omega, delta_servo) from one run into the next -- e.g. the
    # up-then-down hysteresis sweep, where restarting the servo at centre would
    # inject a spurious transient and fake a direction dependence.
    delta_servo0_deg: float = 0.0
    theta_cmd_deg: float = 0.0      # commanded (target) pitch
    wn: float = 6.0                 # design natural frequency, rad/s
    zeta: float = 0.7               # design damping ratio
    Ki: float = 0.0                 # integral gain (0 => pure PD)
    bias_torque: float = 0.0        # constant disturbance torque, N*m
    gimbal_limit_deg: float = 5.0   # hard actuator limit, +/- deg
    # Servo time constant, s. 0.0106 s = 1/(2*pi*15 Hz): a hobby servo's small-
    # signal bandwidth. tau_servo=0 bypasses the lag entirely and reproduces the
    # Phase 0.2 behavior bit-for-bit (the 0.2 scenario library pins it to 0).
    tau_servo: float = 0.0106
    # Where the +/-5 deg limit sits relative to the servo lag:
    #   "clamp_then_lag" (DEFAULT) -- firmware clamps the command, then the servo
    #       lags toward the already-clamped target. The servo state can never
    #       exceed the rail, so there is NO windup hiding in the servo. This is
    #       the faithful model of a software output limit and what we fly.
    #   "lag_then_clamp" -- servo lags the raw command and a MECHANICAL stop
    #       clips the servo output. The servo state itself winds up past the rail
    #       and must unwind before the gimbal leaves the stop: a second, hidden
    #       integrator. Provided for comparison only.
    servo_order: str = "clamp_then_lag"
    antiwindup: str = "none"        # "none" | "conditional" | "back_calc"
    Tt: float = 0.1                 # back-calc tracking time constant, s
    t_end: float = 3.0
    dt: float = 0.001               # PLANT integration step, s (dt_plant)
    # Controller period, s (ZOH). 0.0 => run the controller every plant step
    # (dt_ctrl = dt_plant), which is the Phase 0.2 behavior. Set > dt to model a
    # finite control rate; the extra delay is ~dt_ctrl/2 (see Phase 0.3 notes).
    dt_ctrl: float = 0.0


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
    dt = scn.dt                          # plant step

    # Control-rate decimation: run the controller once every `decim` plant steps
    # and hold its output (zero-order hold) in between. decim=1 (dt_ctrl<=dt) is
    # the Phase 0.2 behavior: controller every plant step.
    dt_ctrl = scn.dt_ctrl if scn.dt_ctrl > 0.0 else dt
    decim = max(1, int(round(dt_ctrl / dt)))
    dt_ctrl = decim * dt                 # snap to an integer multiple of dt

    # Accuracy guard (Phase 0.3): the plant integrator and loop phase need the
    # step small vs the servo pole. Enforce dt_plant <= tau/10 and expose margin.
    if scn.tau_servo > 0.0 and dt > scn.tau_servo / 10.0 + 1e-15:
        raise ValueError(
            f"dt_plant={dt*1e3:.3f} ms violates dt<=tau/10={scn.tau_servo*1e2:.3f} ms "
            f"(tau={scn.tau_servo*1e3:.3f} ms). Reduce dt.")

    n = int(scn.t_end / dt)
    hist = {key: np.zeros(n) for key in
            ("t", "theta", "omega", "delta_cmd", "delta_clamped",
             "delta_servo", "delta_act", "i_term")}

    theta = np.deg2rad(scn.theta0_deg)
    omega = np.deg2rad(scn.omega0_deg)
    theta_cmd = np.deg2rad(scn.theta_cmd_deg)
    i_term = 0.0        # integral contribution to gimbal, rad (Ki folded in)
    delta_servo = np.deg2rad(scn.delta_servo0_deg)   # servo POSITION, rad
    delta_raw = 0.0     # last controller output (held between control ticks)
    delta_clamped = 0.0 # firmware-clamped command (held between control ticks)
    saturated = False

    # Exact zero-order-hold discretization of d(ds)/dt = (target - ds)/tau over
    # one PLANT step: ds += (1 - exp(-dt/tau)) * (target - ds). Exact for any dt
    # (never overshoots), so the dt<=tau/10 guard above is about the plant/loop,
    # not the servo.
    if scn.tau_servo > 0.0:
        servo_alpha = 1.0 - np.exp(-dt / scn.tau_servo)

    for i in range(n):
        # ===== Controller (PID), at the control rate; held (ZOH) otherwise =====
        if i % decim == 0:
            e = theta_cmd - theta
            # Derivative feedback from MEASURED rate omega, never d/dt of theta.
            # d(e)/dt = -omega because theta_cmd is constant here.
            delta_raw = Kp * e + i_term + Kd * (-omega)

            # Firmware output limit: this is the ONE saturation the anti-windup
            # keys off. It is a property of the COMMAND vs the limit, independent
            # of the servo -- so with lag it does not false-trigger on the servo
            # merely travelling (delta_act != delta_raw on every ordinary tick).
            delta_clamped = np.clip(delta_raw, -lim, lim)
            saturated = delta_raw != delta_clamped

            # ----- Integrator update (anti-windup lives here) -----
            if scn.antiwindup == "none":
                i_term += scn.Ki * e * dt_ctrl

            elif scn.antiwindup == "conditional":
                # Freeze the integrator only when saturated AND integrating would
                # push the COMMAND deeper into the same rail (sign(e)==sign(raw)).
                pushing_deeper = saturated and (np.sign(e) == np.sign(delta_raw))
                if not pushing_deeper:
                    i_term += scn.Ki * e * dt_ctrl

            elif scn.antiwindup == "back_calc":
                # Bleed toward the value that keeps the command at the limit, at
                # rate (delta_clamped - delta_raw)/Tt. Keyed on the FIRMWARE CLAMP
                # (clamped - raw), NOT on delta_act: with lag, delta_act != raw on
                # every ordinary transient, so bleeding on delta_act would drain
                # the integrator continuously with nothing actually saturated.
                i_term += (scn.Ki * e + (delta_clamped - delta_raw) / scn.Tt) * dt_ctrl

            else:
                raise ValueError(f"unknown antiwindup mode: {scn.antiwindup!r}")

        # ===== Servo lag =====
        # clamp_then_lag (default): servo chases the already-clamped command, so
        # its state never exceeds the rail (no hidden windup). lag_then_clamp:
        # servo chases the raw command and a mechanical stop clips its output.
        target = delta_clamped if scn.servo_order == "clamp_then_lag" else delta_raw
        if scn.tau_servo > 0.0:
            delta_servo += servo_alpha * (target - delta_servo)
        else:
            delta_servo = target
        delta_act = np.clip(delta_servo, -lim, lim)   # mechanical stop (no-op for clamp_then_lag)

        # ===== Plant dynamics (uses the DELIVERED gimbal) =====
        torque = T * L * np.sin(delta_act) + scn.bias_torque
        alpha = torque / I

        # Semi-implicit Euler: update rate, then angle.
        omega += alpha * dt
        theta += omega * dt

        hist["t"][i] = i * dt
        hist["theta"][i] = theta
        hist["omega"][i] = omega
        hist["delta_cmd"][i] = delta_raw          # raw controller output (pre-clamp)
        hist["delta_clamped"][i] = delta_clamped
        hist["delta_servo"][i] = delta_servo
        hist["delta_act"][i] = delta_act
        hist["i_term"][i] = i_term

    return hist


def metrics(scn: Scenario, h):
    """Scalar diagnostics for one run. Shared by summarize() and the sweeps.

    'overshoot' = worst excursion to the OPPOSITE side of the target from where
    we started. For a positive theta0 recovering to 0 that is the most-negative
    theta reached -- this, not peak|theta| (which is just the initial condition),
    is what reveals integrator windup and lost damping.

    Two distinct saturation measures (they differ once the servo lags):
      clip_time -- seconds the CONTROLLER asked for more than the limit (the
                   firmware clamp was active). This drives windup and is what the
                   anti-windup logic keys off.
      rail_time -- seconds the AIRFRAME actually felt the gimbal at the stop
                   (|delta_act| >= limit). With clamp_then_lag the servo reaches
                   the rail LATE and leaves it late, so rail_time < clip_time.
    """
    lim = scn.gimbal_limit_deg
    cmd_deg = np.rad2deg(h["delta_cmd"])       # raw controller output
    act_deg = np.rad2deg(h["delta_act"])       # delivered to airframe
    theta_deg = np.rad2deg(h["theta"])
    clipped = np.abs(cmd_deg) > lim + 1e-9
    # "at the rail" = within 1% of the stop. A strict == would read ~0 under
    # clamp_then_lag, where the servo asymptotes toward the rail without crossing.
    railed = np.abs(act_deg) >= 0.99 * lim

    start_sign = np.sign(scn.theta0_deg) or 1.0
    overshoot = -start_sign * (start_sign * theta_deg).min()   # signed, opposite side
    settle_idx = np.where(np.abs(theta_deg) > 0.5)[0]
    t_settle = h["t"][settle_idx[-1]] if len(settle_idx) else 0.0
    # "Settled" = actually inside the band at the end, not just ran out of time.
    settled = len(settle_idx) == 0 or settle_idx[-1] < len(theta_deg) - 1

    return {
        "peak_cmd": np.abs(cmd_deg).max(),
        "peak_theta": np.abs(theta_deg).max(),
        "clip_frac": clipped.mean(),
        "t_first_clip": h["t"][np.argmax(clipped)] if clipped.any() else None,
        "clip_time": clipped.sum() * scn.dt,
        "rail_time": railed.sum() * scn.dt,
        "overshoot": overshoot,
        "t_settle": t_settle,
        "settled": settled,
    }


def summarize(scn: Scenario, h):
    """One-line diagnostic: clipping, overshoot past target, and settling."""
    m = metrics(scn, h)
    if m["t_first_clip"] is not None:
        clip_str = (f"CLIPS at t={m['t_first_clip']:.3f}s "
                    f"({100.0*m['clip_frac']:.0f}% of run)")
    else:
        clip_str = "no clipping"
    print(f"  [{scn.name}]")
    print(f"     peak cmd = {m['peak_cmd']:5.2f} deg | {clip_str}")
    print(f"     overshoot past target = {m['overshoot']:+.2f} deg | "
          f"settled (|theta|<0.5) by {m['t_settle']:.2f}s")
    if scn.tau_servo > 0.0:
        print(f"     firmware clamp active {m['clip_time']*1e3:.0f} ms | "
              f"gimbal at rail {m['rail_time']*1e3:.0f} ms")


# ---------------- Scenario library ----------------
# NOTE (Phase 0.3): tau_servo now DEFAULTS to 10.6 ms. Every Phase-0.2 scenario
# below pins tau_servo=0.0 -- they ARE the no-lag reference, and the regression
# guards in __main__ depend on them reproducing the 0.2 numbers exactly.

# Group A: does the +/-5 deg clamp matter? Provoke it.
BASELINE_PD_10 = Scenario(
    name="PD baseline, theta0=10 (regression)",
    theta0_deg=10.0, Ki=0.0, tau_servo=0.0)          # peak cmd 2.61 deg -> never clips
PD_30 = Scenario(
    name="PD, theta0=30 (saturates)",
    theta0_deg=30.0, Ki=0.0, tau_servo=0.0)          # peak cmd 7.84 deg -> clips
HIGHGAIN_10 = Scenario(
    name="High-gain wn=12, theta0=10 (saturates)",
    theta0_deg=10.0, wn=12.0, Ki=0.0, tau_servo=0.0) # peak cmd 10.45 deg -> clips hard

# Group B: integrator windup vs anti-windup.
# theta0=30 saturates the actuator on the way down, and a 0.2 N*m bias means
# the integrator has real work to do (steady-state delta ~ -2.55 deg). Without
# anti-windup it over-integrates during the saturated approach and overshoots.
WINDUP_NONE = Scenario(
    name="PID+bias, theta0=30, NO anti-windup",
    theta0_deg=30.0, Ki=0.3, bias_torque=0.2, antiwindup="none", t_end=5.0,
    tau_servo=0.0)
WINDUP_COND = Scenario(
    name="PID+bias, theta0=30, conditional anti-windup",
    theta0_deg=30.0, Ki=0.3, bias_torque=0.2, antiwindup="conditional", t_end=5.0,
    tau_servo=0.0)
WINDUP_BACKCALC = Scenario(
    name="PID+bias, theta0=30, back-calculation anti-windup",
    theta0_deg=30.0, Ki=0.3, bias_torque=0.2, antiwindup="back_calc", t_end=5.0,
    tau_servo=0.0)

# Windup severity scales with how LONG the actuator stays pinned. At theta0=30
# it saturates for only ~150 ms, so the excess overshoot is a modest ~1 deg.
# Push theta0 to 60 (saturated far longer) and the same mechanism becomes
# dangerous -- this is where anti-windup stops being cosmetic.
WINDUP_BAD_NONE = Scenario(
    name="PID+bias, theta0=60, NO anti-windup",
    theta0_deg=60.0, Ki=0.3, bias_torque=0.2, antiwindup="none", t_end=6.0,
    tau_servo=0.0)
WINDUP_BAD_COND = Scenario(
    name="PID+bias, theta0=60, conditional anti-windup",
    theta0_deg=60.0, Ki=0.3, bias_torque=0.2, antiwindup="conditional", t_end=6.0,
    tau_servo=0.0)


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
    OUT_DIR.mkdir(exist_ok=True)
    print("=== Group A: does the +/-5 deg clamp matter? ===")
    groupA = [BASELINE_PD_10, PD_30, HIGHGAIN_10]
    histsA = [simulate(s) for s in groupA]
    for s, h in zip(groupA, histsA):
        summarize(s, h)
    plot_saturation(groupA, histsA, OUT_DIR / "phase02_saturation.png")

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
    plot_windup(groupB, histsB, OUT_DIR / "phase02_windup.png",
                "Integrator windup vs anti-windup (theta0=30, +0.2 N*m bias, Ki=0.3)")

    print("\n=== Group B': same mechanism, theta0=60 (windup turns dangerous) ===")
    groupBb = [WINDUP_BAD_NONE, WINDUP_BAD_COND]
    histsBb = [simulate(s) for s in groupBb]
    for s, h in zip(groupBb, histsBb):
        summarize(s, h)
    plot_windup(groupBb, histsBb, OUT_DIR / "phase02_windup_severe.png",
                "Windup turns dangerous (theta0=60, +0.2 N*m bias, Ki=0.3)")
    print("\nDone.")
