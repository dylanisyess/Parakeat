"""
Phase 0.3 -- LINEAR analysis of plant + servo, straight from the cubic roots.

No time-domain simulation here. The closed loop with a first-order servo and
pole-placement PD gains (small-angle, unsaturated) is exactly third order:

    tau*s^3 + s^2 + 2*zeta*wn*s + wn^2 = 0            (kKd=2*zeta*wn, kKp=wn^2)

Everything the review asked to be "verified against exact roots, not algebra"
is computed here by factoring that cubic and reading off the dominant complex
pair (zeta_eff, wn_eff) and the real servo pole.

Two closed-form approximations are compared to the exact roots:
    naive:      zeta_eff = zeta - wn*tau/2               (Kd_eff = Kd - tau*Kp only)
    corrected:  zeta_eff = zeta + wn*tau*(zeta^2 - 1/2)  (also the reduced-inertia term)
The corrected one crosses zero slope at zeta = 1/sqrt(2); below it lag erodes
damping, above it lag improves damping. Both are first order in wn*tau and are
only trustworthy for wn*tau << 1.
"""

from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from pitch_1dof import k

REPO_ROOT = Path(__file__).resolve().parent.parent
FIG_DIR = REPO_ROOT / "TVC_Rocket_Notes" / "figures"

TAU = 0.0106
ZETA = 0.7

C_EXACT = "#222222"   # ground truth (exact roots)
C_NAIVE = "#C96A28"   # orange -- the wrong formula
C_CORR = "#3D71C9"    # blue  -- the corrected formula
C_G = "#4E9A51"       # green (third series where needed)


def effective_modes(wn, zeta=ZETA, tau=TAU):
    """Exact (zeta_eff, wn_eff, servo_pole) from the plant+servo cubic.

    Returns servo_pole as the most-negative real root. If the dominant pair is
    real (overdamped), zeta_eff is returned as >=1 with wn_eff = |that root| and
    the complex fields are NaN.
    """
    coeffs = [tau, 1.0, 2 * zeta * wn, wn**2]
    r = np.roots(coeffs)
    cpx = r[np.abs(r.imag) > 1e-9]
    reals = r[np.abs(r.imag) <= 1e-9].real
    servo_pole = reals.min() if len(reals) else np.nan
    if len(cpx) == 0:
        # overdamped: two slow real poles + fast servo pole; "zeta_eff" ill-defined
        slow = np.sort(reals)[-1]        # closest to zero
        return (np.nan, abs(slow), servo_pole)
    root = cpx[np.argmax(cpx.real)]      # dominant (least-damped) pair
    wn_eff = abs(root)
    return (-root.real / wn_eff, wn_eff, servo_pole)


def zeta_eff_naive(wn, zeta=ZETA, tau=TAU):
    return zeta - wn * tau / 2.0


def zeta_eff_corrected(wn, zeta=ZETA, tau=TAU):
    return zeta + wn * tau * (zeta**2 - 0.5)


def wn_crit(zeta=ZETA, tau=TAU):
    return 2 * zeta / tau


def ceiling_report(zeta=ZETA, tau=TAU):
    """Practical loop-speed ceilings from exact roots, with explicit criteria."""
    print("=== Loop-speed ceilings from EXACT roots (zeta=%.2f, tau=%.1f ms) ===" %
          (zeta, tau * 1e3))
    wns = np.arange(4.0, wn_crit(zeta, tau), 0.5)
    zeff = np.array([effective_modes(w, zeta, tau)[0] for w in wns])
    weff = np.array([effective_modes(w, zeta, tau)[1] for w in wns])
    sp = np.array([abs(effective_modes(w, zeta, tau)[2]) for w in wns])

    def first_fail(mask):
        bad = np.where(~mask)[0]
        return wns[bad[0]] if len(bad) else np.nan

    wn_2nd = first_fail(sp >= 3 * weff)     # servo pole 3x faster than the pair
    wn_z50 = first_fail(zeff >= 0.5)        # still adequately damped
    print(f"  wn_crit (hard stability, zeta_eff=0)          = {wn_crit(zeta,tau):6.1f} rad/s")
    print(f"  wn where zeta_eff drops below 0.5             = {wn_z50:6.1f} rad/s")
    print(f"  wn where 2nd-order approx breaks (|sp|<3*weff)= {wn_2nd:6.1f} rad/s")
    print(f"  (old naive '30% erosion -> wn~40' was an artifact of the wrong formula:")
    m = effective_modes(40.0, zeta, tau)
    print(f"   at wn=40 the TRUE zeta_eff={m[0]:.3f} (42% erosion), wn_eff={m[1]:.1f}, "
          f"servo pole={m[2]:.1f})")
    return wn_2nd, wn_z50


def plot_zeta_eff_formulas():
    """zeta_eff vs wn at zeta=0.7: exact roots vs naive vs corrected, with the
    two ceilings marked and the region where the first-order formulas break."""
    wns = np.linspace(1, 80, 400)
    zex = np.array([effective_modes(w)[0] for w in wns])
    wn_2nd, wn_z50 = _quiet_ceilings()

    fig, ax = plt.subplots(figsize=(10, 6))
    ax.plot(wns, zex, color=C_EXACT, lw=2.4, label="exact cubic roots (truth)")
    ax.plot(wns, zeta_eff_naive(wns), color=C_NAIVE, lw=1.8, ls="--",
            label=r"naive  $\zeta-\omega_n\tau/2$")
    ax.plot(wns, zeta_eff_corrected(wns), color=C_CORR, lw=1.8, ls="-.",
            label=r"corrected  $\zeta+\omega_n\tau(\zeta^2-\frac{1}{2})$")
    ax.axhline(ZETA, color="k", lw=0.7, alpha=0.4)
    ax.axhline(0.5, color="k", lw=0.6, ls=":", alpha=0.5)

    ax.axvline(wn_z50, color=C_G, lw=1.2, ls="--", alpha=0.9)
    ax.axvline(wn_2nd, color="#8E44AD", lw=1.2, ls="--", alpha=0.9)
    ax.text(wn_2nd - 0.6, 0.14, f"2nd-order approx breaks\n(|servo pole| < 3 wn_eff)\nwn ~ {wn_2nd:.0f}",
            fontsize=8, ha="right", color="#8E44AD")
    ax.text(wn_z50 + 1.0, 0.62, f"zeta_eff < 0.5\nwn ~ {wn_z50:.0f}",
            fontsize=8, ha="left", color=C_G)
    ax.text(14, 0.685, "design zeta = 0.70", fontsize=8, color="k", va="bottom")

    ax.set_xlabel("Design natural frequency  wn  (rad/s)")
    ax.set_ylabel("Effective damping  zeta_eff")
    ax.set_title("zeta_eff vs loop speed: naive formula fails immediately; corrected\n"
                 "formula holds only while wn*tau is small; past ~15 rad/s use exact roots")
    ax.set_ylim(0, 0.85)
    ax.set_xlim(1, 80)
    ax.legend(fontsize=9, loc="upper right")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    path = FIG_DIR / "0.3-zeta-eff-formulas.png"
    fig.savefig(path, dpi=150)
    print(f"  saved {path}")


def _quiet_ceilings(zeta=ZETA, tau=TAU):
    wns = np.arange(4.0, wn_crit(zeta, tau), 0.5)
    zeff = np.array([effective_modes(w, zeta, tau)[0] for w in wns])
    sp = np.array([abs(effective_modes(w, zeta, tau)[2]) for w in wns])
    weff = np.array([effective_modes(w, zeta, tau)[1] for w in wns])
    wn_2nd = wns[np.where(~(sp >= 3 * weff))[0][0]]
    wn_z50 = wns[np.where(~(zeff >= 0.5))[0][0]]
    return wn_2nd, wn_z50


def plot_wncrit_vs_invtau():
    """wn_crit(measured from exact roots) vs 1/tau -- must be a line through the
    origin with slope 2*zeta. (Analytic identity; this is the sanity plot.)"""
    taus = np.linspace(0.004, 0.03, 30)
    inv = 1.0 / taus
    wnc = np.array([wn_crit(ZETA, t) for t in taus])
    slope = np.polyfit(inv, wnc, 1)[0]

    fig, ax = plt.subplots(figsize=(8, 6))
    ax.plot(inv, wnc, "o", color=C_CORR, ms=5, label="wn_crit = 2*zeta/tau (exact Routh)")
    xline = np.array([0, inv.max() * 1.02])
    ax.plot(xline, 2 * ZETA * xline, color=C_EXACT, lw=1.5,
            label=f"line through origin, slope 2*zeta = {2*ZETA:.2f}")
    ax.set_xlabel("1 / tau  (1/s)")
    ax.set_ylabel("wn_crit  (rad/s)")
    # The old second title line quoted a "time-domain measured slope 1.44
    # (+2.8 %)" that this function never computed (hard-coded). Removed in the
    # Phase 0.3 validation; that +2.8 % was plant-integrator bias (see
    # sim/phase03_convergence.py). This plot is an ANALYTIC identity only.
    ax.set_title(f"Continuous-time PD edge: wn_crit = 2*zeta/tau (slope {slope:.2f})\n"
                 f"analytic Routh-Hurwitz identity, not a time-domain measurement")
    ax.set_xlim(0, inv.max() * 1.02)
    ax.set_ylim(0, wnc.max() * 1.05)
    ax.legend(fontsize=9, loc="upper left")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    path = FIG_DIR / "0.3-wncrit-vs-invtau.png"
    fig.savefig(path, dpi=150)
    print(f"  saved {path}")


if __name__ == "__main__":
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    ceiling_report()
    plot_zeta_eff_formulas()
    plot_wncrit_vs_invtau()
    print("servo_analysis done.")
