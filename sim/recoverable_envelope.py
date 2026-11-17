"""
Phase 0.2 final item: recoverable-envelope map over initial conditions.

Sweeps (theta0, omega0) on the EXISTING closed loop from pitch_1dof.py --
PID with conditional anti-windup, +/-5 deg gimbal clamp, no bias torque.
Each grid point reuses simulate() directly, so there is exactly one
implementation of the control loop in this repo (no vectorized copy that
could drift out of sync with the regression-guarded one).

RECOVERED iff, within a 3.0 s run:
  - |theta| < 2 deg continuously over the final 0.3 s, and
  - |theta| never exceeds 45 deg, and
  - the last time |theta| >= 2 deg is <= 2.5 s (recovery inside the burn window).

Run:  python sim/recoverable_envelope.py   (~40 s for the 61x61 grid)
"""

import dataclasses
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch

from pitch_1dof import Scenario, simulate, k, controller_samples, GIMBAL_LIMIT_DEG

REPO_ROOT = Path(__file__).resolve().parent.parent
# Curated figures live here. The old repo-root figures/ folder is retired and
# does not exist on a clean checkout -- writing there made this script's final
# savefig raise FileNotFoundError, which is the same failure mode that shadowed
# the Phase 0.2 asserts. mkdir below so it can never silently vanish again.
FIG_DIR = REPO_ROOT / "TVC_Rocket_Notes" / "figures"

# ---------------- Sweep definition ----------------
THETA0_DEG = np.arange(0.0, 60.0 + 0.5, 1.0)      # 0..60 step 1  (61)
OMEGA0_DEG = np.arange(-150.0, 150.0 + 0.5, 5.0)  # -150..150 step 5  (61)

BASE = Scenario(
    name="envelope point",
    Ki=0.3, antiwindup="conditional",
    bias_torque=0.0, gimbal_limit_deg=GIMBAL_LIMIT_DEG,
    tau_servo=0.0,          # Phase 0.2 envelope = NO servo lag (reference)
    t_end=3.0, dt=0.001,
)

# Classification thresholds
SETTLE_BAND_DEG = 2.0     # |theta| must end below this
HOLD_WINDOW_S = 0.3       # ... continuously for this long at the end
DEPART_LIMIT_DEG = 45.0   # instant fail if ever exceeded
BURN_WINDOW_S = 2.5       # recovery must be achieved by this time


def classify(hist, dt=None):
    """Return True (RECOVERED) / False (FAILED) per the three criteria.

    Target-relative (e = theta - theta_ref; every envelope run commands 0) and
    read at CONTROLLER SAMPLE INSTANTS (pitch_1dof.controller_samples), initial
    state included. `dt` is accepted for backward compatibility and unused: the
    hold window is counted in controller ticks. (Historical envelope runs used
    dt = dt_ctrl = 1 ms, where substeps and controller instants coincide; the
    old "+ dt" compensated a timestamp bug that is now fixed at the source.)
    """
    t_k, th = controller_samples(hist, "theta")
    Tc = hist["meta"]["dt_ctrl"]
    e = np.abs(np.rad2deg(th - hist["meta"]["theta_ref"]))
    if e.max() > DEPART_LIMIT_DEG:
        return False
    hold_n = int(round(HOLD_WINDOW_S / Tc))
    if not np.all(e[-hold_n:] < SETTLE_BAND_DEG):
        return False
    outside = np.where(e >= SETTLE_BAND_DEG)[0]
    t_recover = t_k[outside[-1]] if len(outside) else 0.0
    return t_recover <= BURN_WINDOW_S


def sweep():
    """Run the grid. Returns bool array shaped (len(OMEGA0), len(THETA0))."""
    recovered = np.zeros((len(OMEGA0_DEG), len(THETA0_DEG)), dtype=bool)
    for j, th0 in enumerate(THETA0_DEG):
        for i, om0 in enumerate(OMEGA0_DEG):
            scn = dataclasses.replace(BASE, theta0_deg=th0, omega0_deg=om0)
            recovered[i, j] = classify(simulate(scn), scn.dt)
        print(f"\r  sweeping theta0 = {th0:4.0f} deg "
              f"({j+1}/{len(THETA0_DEG)} columns)", end="", flush=True)
    print()
    return recovered


def plot_envelope(recovered, path):
    C_RECOVERED = "#3D71C9"   # validated CVD-safe pair (blue / orange)
    C_FAILED = "#C96A28"

    fig, ax = plt.subplots(figsize=(9, 7))
    # pcolormesh wants cell EDGES; grid values are cell centers
    dx = THETA0_DEG[1] - THETA0_DEG[0]
    dy = OMEGA0_DEG[1] - OMEGA0_DEG[0]
    xe = np.concatenate([THETA0_DEG - dx / 2, [THETA0_DEG[-1] + dx / 2]])
    ye = np.concatenate([OMEGA0_DEG - dy / 2, [OMEGA0_DEG[-1] + dy / 2]])
    ax.pcolormesh(xe, ye, recovered.astype(int),
                  cmap=ListedColormap([C_FAILED, C_RECOVERED]),
                  vmin=0, vmax=1, alpha=0.85, rasterized=True)

    # Physics overlay: torque-limited stopping parabola. With the gimbal pinned
    # at 5 deg, max angular accel is alpha_max = k*sin(5 deg). Bang-bang stopping
    # from (theta0, omega0>0) needs omega0^2/(2*alpha_max) deg of travel; the
    # 45-deg departure limit is breached when theta0 + that distance > 45.
    alpha_max = np.rad2deg(k * np.sin(np.deg2rad(BASE.gimbal_limit_deg)))   # deg/s^2, ~689
    th_line = np.linspace(0, 45, 200)
    ax.plot(th_line, np.sqrt(2 * alpha_max * (45.0 - th_line)), "k--", lw=1.3,
            label=None, zorder=4)
    ax.annotate("bang-bang stopping limit\n"
                r"$\omega_0=\sqrt{2\,\alpha_{max}(45°-\theta_0)}$",
                xy=(35.0, np.sqrt(2 * alpha_max * 10.0)), xytext=(8, 105),
                fontsize=8.5, color="black",
                arrowprops=dict(arrowstyle="-", lw=0.7, color="black"))
    ax.set_xlim(xe[0], xe[-1])
    ax.set_ylim(ye[0], ye[-1])

    # The two initial conditions used in the Phase 0.2 time-series figures
    for th0, lbl in [(10.0, "theta0=10 baseline"), (30.0, "theta0=30 saturation case")]:
        ax.plot(th0, 0.0, marker="o", ms=9, mfc="white", mec="black", mew=1.4, zorder=5)
        ax.annotate(lbl, (th0, 0.0), xytext=(th0 + 1.5, 14), fontsize=8.5,
                    color="black",
                    arrowprops=dict(arrowstyle="-", lw=0.7, color="black"))

    ax.axhline(0, color="k", lw=0.6, alpha=0.4)
    ax.set_xlabel("Initial pitch angle  theta0  (deg)")
    ax.set_ylabel("Initial pitch rate  omega0  (deg/s)")
    ax.set_title("Recoverable envelope -- PID + conditional anti-windup, "
                 "+/-5 deg gimbal\n(recover to |theta|<2 deg by t=2.5 s "
                 "without ever exceeding 45 deg)")
    ax.legend(handles=[Patch(fc=C_RECOVERED, label="RECOVERED"),
                       Patch(fc=C_FAILED, label="FAILED")],
              loc="upper right", fontsize=9, framealpha=0.95)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    print(f"  saved {path}")


def boundary_report(recovered):
    """Text description of the envelope edge, incl. the omega0 (a)symmetry."""
    print("\n  Recoverable omega0 range vs theta0 (deg/s):")
    for th0 in (0, 10, 20, 30, 40, 50, 60):
        j = np.argmin(np.abs(THETA0_DEG - th0))
        ok = OMEGA0_DEG[recovered[:, j]]
        if len(ok):
            print(f"    theta0={th0:3d}:  [{ok.min():+6.0f}, {ok.max():+6.0f}]")
        else:
            print(f"    theta0={th0:3d}:  none recoverable")


if __name__ == "__main__":
    recovered = sweep()

    # Regression guard: the Phase 0 baseline initial condition must be inside.
    i10 = np.argmin(np.abs(THETA0_DEG - 10.0))
    i0 = np.argmin(np.abs(OMEGA0_DEG - 0.0))
    assert recovered[i0, i10], \
        "REGRESSION: (theta0=10 deg, omega0=0) must classify RECOVERED"
    print("  [regression OK] (theta0=10, omega0=0) is RECOVERED")

    frac = 100.0 * recovered.mean()
    print(f"  {recovered.sum()} / {recovered.size} points recovered ({frac:.0f}%)")
    boundary_report(recovered)
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    plot_envelope(recovered, FIG_DIR / "0.2_recoverable_envelope.png")
