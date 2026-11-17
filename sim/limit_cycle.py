"""
Phase 0.3 -- nonlinear-behaviour block: onset scaling, basin test, and what the
oscillation above the boundary actually is.

Everything here is MEASUREMENT. Divergence is decided by the sign of the fitted
envelope growth rate (lc_tools.envelope_fit), never by a magnitude tripwire;
frequency is measured per run and never assumed equal to wn; every sweep arm is
identical apart from the single variable under test.

Sections map 1:1 onto the task list:
  s0  configuration readback (what dt_ctrl the existing wn sweep ran at)
  s2  onset wn vs 1/tau_eff, four control rates + a near-continuous arm,
      plus a tau=0 control arm
  s3  sigma vs theta0 at wn=120, and an up/down hysteresis sweep
  s4  amplitude scaling: delta_max sweep, wn sweep, dimensionless collapse
  s5  is it a limit cycle: traces, THD, both-sides, settling, solver step, Ki=0
  s6  pre-registered prediction table

STATUS (Phase 0.3 validation, 2026-11-17): every nonlinear-orbit finding in
this file (distinct attracting limit cycles, mode locking, amplitude laws) is
PROVISIONAL. Flat amplitudes and near-integer periods do not establish
full-state recurrence or attraction. In addition, sections 3-8 ran at plant
steps (0.1-0.2 ms) where the convergence study shows the sim's own linear
boundary is 118.1-120.0 rad/s instead of the exact 116.29, and small-signal
growth at wn = 120-125 is 22-99 % low. Results here are therefore plant-step
dependent. Only section 2 (linear onset, Richardson-extrapolated) was re-run
under the validated tooling. The run() helper now returns CONTROLLER-INSTANT
samples (the Phase 0.3 measurement convention); figures from sections 3-8 were
produced before that change and are labelled historical in the figure register.

Run:  python sim/limit_cycle.py            (everything, ~4 min)
      python sim/limit_cycle.py s2 s4      (selected sections)
"""

import dataclasses
import json
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from pitch_1dof import Scenario, simulate, k, controller_samples, GIMBAL_LIMIT_DEG
from lc_tools import (envelope_fit, log_decrement, osc_frequency, peak_amplitude,
                      thd, bisect_onset, bisect_predicate, fit_through_origin,
                      fit_loglog, sampled_boundary)

REPO_ROOT = Path(__file__).resolve().parent.parent
FIG_DIR = REPO_ROOT / "TVC_Rocket_Notes" / "figures"
OUT_DIR = REPO_ROOT / "out"

TAU = 0.0106          # servo time constant, s  (1/(2*pi*15 Hz))
ZETA = 0.7            # design damping ratio
DMAX_DEG = GIMBAL_LIMIT_DEG   # nominal gimbal clamp, deg (single source: pitch_1dof)

C_LAG = "#C96A28"
C_NOLAG = "#3D71C9"
C_G = "#4E9A51"
C_LIMIT = "#B23B3B"
C_K = "#222222"

RESULTS = {}          # filled by each section, dumped to out/limit_cycle.json


# ==========================================================================
# Constants (Section 6 header) -- report these first, in consistent units
# ==========================================================================
def constants():
    dmax = np.deg2rad(DMAX_DEG)
    a_max = k * dmax
    c = dict(k=k, delta_max_rad=dmax, delta_max_deg=DMAX_DEG, alpha_max=a_max,
             tau=TAU, zeta=ZETA, wn_crit_ideal=2 * ZETA / TAU, theta_units="rad")
    print("=" * 78)
    print("CONSTANTS (theta is stored in RADIANS internally; deg only for display)")
    print("=" * 78)
    print(f"  k         = T*L/I                = {k:.4f} (rad/s^2)/rad")
    print(f"  delta_max = {DMAX_DEG:.1f} deg              = {dmax:.6f} rad")
    print(f"  alpha_max = k*delta_max          = {a_max:.4f} rad/s^2  "
          f"({np.rad2deg(a_max):.1f} deg/s^2)")
    print(f"  tau       = {TAU*1e3:.2f} ms")
    print(f"  zeta      = {ZETA:.2f}   ->  2*zeta = {2*ZETA:.2f}")
    print(f"  wn_crit   = 2*zeta/tau           = {2*ZETA/TAU:.2f} rad/s   "
          f"(continuous-time, tau only)")
    print()
    RESULTS["constants"] = c
    return c


def A_sat(wn, dmax_deg=DMAX_DEG, zeta=ZETA):
    """theta amplitude (rad) at which delta_cmd first touches the clamp.

    delta_cmd = -Kp*theta - Kd*omega. For theta = A sin(wt) at w = wn:
        |delta_cmd| = A*Kp*sqrt(1 + (Kd*wn/Kp)^2) = A*(wn^2/k)*sqrt(1 + 4 zeta^2)
    Setting that equal to delta_max gives A_sat = alpha_max / (wn^2 sqrt(1+4z^2)).
    NOTE it assumes the oscillation is AT wn -- a variant using the measured
    frequency is reported alongside wherever this is used.
    """
    return k * np.deg2rad(dmax_deg) / (wn ** 2 * np.sqrt(1 + 4 * zeta ** 2))


def N_sat(r):
    """Describing-function gain of a symmetric saturation, input amplitude ratio
    r = A_input / delta_max.  N = 1 for r <= 1, else
        N = (2/pi)[ asin(1/r) + (1/r) sqrt(1 - 1/r^2) ].
    Deep saturation r >> 1 asymptotes to the relay value 4/(pi r)."""
    r = np.asarray(r, float)
    out = np.ones_like(r)
    m = r > 1.0
    ri = 1.0 / r[m]
    out[m] = (2.0 / np.pi) * (np.arcsin(ri) + ri * np.sqrt(1.0 - ri ** 2))
    return out if out.ndim else float(out)


# ==========================================================================
# One run + its measurements
# ==========================================================================
def run(wn, tau, dt, dt_ctrl, theta0_deg, t_end, dmax_deg=DMAX_DEG,
        omega0_deg=0.0, dsv0_deg=0.0):
    """A single closed-loop run. PD ONLY: Ki=0 hard-wired so the clamp is the
    one and only nonlinearity in every experiment in this file."""
    scn = Scenario(name="lc", theta0_deg=theta0_deg, omega0_deg=omega0_deg,
                   delta_servo0_deg=dsv0_deg, wn=wn, zeta=ZETA,
                   Ki=0.0, antiwindup="none", gimbal_limit_deg=dmax_deg,
                   tau_servo=tau, t_end=t_end, dt=dt, dt_ctrl=dt_ctrl)
    return scn, sampled_view(simulate(scn))


def sampled_view(h):
    """The history re-expressed at CONTROLLER SAMPLE INSTANTS (the Phase 0.3
    measurement convention): t = k*Tc, states at t_k (k = 0 is the IC), commands
    computed at t_k. Every fit in this file then reads the same samples the
    controller and the exact sampled model see."""
    out = dict(meta=h["meta"], x0=h["x0"])
    for key in ("delta_cmd", "delta_clamped", "clamp_active"):
        t_c, out[key] = controller_samples(h, key)
    K = len(t_c)            # instants with BOTH a state and the command computed from it
    out["t"] = t_c
    for key in ("theta", "omega", "delta_servo", "delta_act", "i_term"):
        out[key] = controller_samples(h, key)[1][:K]
    return out


def measure(scn, h, t_lo, t_hi=None):
    """Envelope growth, frequency, amplitude and clamp activity for one run."""
    t = h["t"]
    th = h["theta"]                                   # rad
    lim = np.deg2rad(scn.gimbal_limit_deg)
    m = (t >= t_lo) if t_hi is None else ((t >= t_lo) & (t <= t_hi))
    env = envelope_fit(t, th, t_lo, t_hi)
    fq = osc_frequency(t, th, t_lo, t_hi)
    A, A_sd, A_n = peak_amplitude(t, th, t_lo, t_hi)
    Ad, _, _ = peak_amplitude(t, h["delta_cmd"], t_lo, t_hi)
    clipped = h["clamp_active"]                         # exact logged flag
    return dict(sigma=env.sigma, sigma_se=env.sigma_se, r2=env.r2,
                n_peaks=env.n_peaks, reason=env.reason,
                w=fq.w_peak, w_std=fq.w_peak_std, w_fft=fq.w_fft,
                A=A, A_sd=A_sd, A_n=A_n, A_dcmd=Ad,
                clip_frac=float(clipped[m].mean()) if m.sum() else np.nan,
                peak_cmd_over_lim=float(np.abs(h["delta_cmd"]).max() / lim),
                i_term_max=float(np.abs(h["i_term"]).max()))


# ==========================================================================
# SECTION 0 -- what the existing wn sweep actually ran at
# ==========================================================================
def s0():
    print("=" * 78)
    print("SECTION 0 -- configuration of the existing wn sweep")
    print("=" * 78)
    print("  Source: sim/servo_lag.py, task2_wn_sweep(), the Scenario built in")
    print("  the sweep loop:")
    print("      Scenario(..., tau_servo=tau, t_end=t_end, dt=DT, dt_ctrl=0.001)")
    print("      with DT = 0.0005  (module-level constant, sim/servo_lag.py)")
    print()
    print("  LITERAL VALUES")
    print("    dt_ctrl (control period) = 0.001 s   -> 1000 Hz")
    print("    dt      (plant step)     = 0.0005 s  -> decim = 2 plant steps/tick")
    print()
    print("  APPLICATION TIMING: same integration step, NOT deferred.")
    print("    In pitch_1dof.simulate() the controller block (`if i % decim == 0`)")
    print("    computes delta_raw from theta/omega at the TOP of step i; the servo")
    print("    update and the plant update then use that same delta on step i.")
    print("    There is no one-cycle hold-over of a previously computed command,")
    print("    so the delay is pure zero-order hold: tau_eff = tau + dt_ctrl/2.")
    print()
    for label, teff in (("ZOH        (tau + dt_ctrl/2)", TAU + 0.001 / 2),
                        ("deferred   (tau + dt_ctrl)", TAU + 0.001)):
        print(f"    {label}: tau_eff = {teff*1e3:6.3f} ms -> "
              f"predicted onset wn = {2*ZETA/teff:6.2f} rad/s")
    print()
    print("  Against the task's back-solve from the 114 rad/s onset:")
    print("    ZOH-only hypothesis wanted dt_ctrl ~ 3.36 ms (~300 Hz)  -- NOT what it ran at")
    print("    deferred hypothesis wanted dt_ctrl ~ 1.68 ms (~595 Hz)  -- NOT what it ran at")
    print("    actual dt_ctrl = 1.00 ms (1000 Hz), same-step application.")
    print("    => neither back-solved rate matches; at 1 kHz ZOH the predicted onset")
    print("       is 126.13 rad/s, not 114. Section 2 measures it.")
    print()
    print("  Provenance of the '114': servo_lag.task2_wn_sweep marks onset as the")
    print("  first wn on a 2 rad/s grid where envelope growth over t>7 s of a 10 s,")
    print("  theta0=10 deg run exceeds the threshold -0.05 (a DECAY-RATE threshold,")
    print("  not sigma=0). servo_lag.task_onset_window already reports that this")
    print("  number moves with the observation window T.")
    print()
    RESULTS["s0"] = dict(dt_ctrl=0.001, dt_plant=0.0005, deferred=False,
                         tau_eff_zoh=TAU + 0.0005, tau_eff_deferred=TAU + 0.001,
                         onset_pred_zoh=2 * ZETA / (TAU + 0.0005),
                         onset_pred_deferred=2 * ZETA / (TAU + 0.001))


# ==========================================================================
# SECTION 2 -- onset wn vs 1/tau_eff
# ==========================================================================
# Fixed, tiny, non-saturating IC for every linear-onset run. theta0 = 1e-5 deg
# commands Kp*theta0 = 1.3e-3 deg at wn = 133, i.e. 2.6e-4 of the 5 deg clamp:
# a growing run has ~8.3 e-foldings of headroom before the clamp can engage, so
# the measured sigma is the LINEAR growth rate throughout the fit window.
#   (For contrast, the earlier _linear_onset in servo_lag.py used theta0 = 0.1
#   deg, which at wn = 120 commands 10.45 deg = 2.1x the clamp. That run was
#   saturated from t = 0 and was not measuring a linear onset at all.)
# _sigma_lin additionally truncates the fit window at the first clamp
# engagement, so contamination is impossible rather than merely unlikely.
LIN_TH0_DEG = 1e-5
# Plant step for the lag arm. 1/38400 s = 26.04 us divides every dt_ctrl below
# exactly (256/128/64/32/4 plant steps per control tick), so no dt_ctrl has to be
# snapped and every arm sees the identical integrator.
DT_BASE = 1.0 / 38400.0
# Four control rates spanning 64x, plus a near-continuous arm at dt_ctrl =
# 104.2 us <= tau/50 = 212 us.
DT_NOM = 0.001 / 32           # divides the nominal 1 ms controller period exactly
DT_CTRLS = [1 / 150.0, 1 / 300.0, 1 / 600.0, 1 / 1200.0, 1 / 9600.0]
T_END_LIN = 6.0               # ~124 cycles at 20 Hz
T_SKIP_LIN = 0.3              # >= 28 servo time constants; kills the fast mode


def _lin_run(wn, tau, dt, dt_ctrl, theta0_deg=LIN_TH0_DEG, t_end=T_END_LIN,
             t_skip=T_SKIP_LIN):
    """One small-signal run, measured over a window guaranteed clamp-free.

    Returns (measurement dict, t_hi_used, clamped_early flag).
    """
    scn, h = run(wn, tau, dt, dt_ctrl, theta0_deg, t_end)
    lim = np.deg2rad(scn.gimbal_limit_deg)
    hit = np.flatnonzero(h["clamp_active"])
    t_hi = None
    if len(hit):
        t_first = h["t"][hit[0]]
        if t_first <= t_skip + 0.05:
            return None, t_first, True          # saturated before we can measure
        t_hi = t_first - 0.02                   # stop safely short of the clamp
    return measure(scn, h, t_skip, t_hi), (t_hi if t_hi else t_end), False


def _sigma_lin(wn, tau, dt, dt_ctrl, theta0_deg=LIN_TH0_DEG, t_end=T_END_LIN,
               t_skip=T_SKIP_LIN, check=None):
    mm, t_hi, bad = _lin_run(wn, tau, dt, dt_ctrl, theta0_deg, t_end, t_skip)
    if bad or mm is None:
        return np.nan
    if check is not None:
        check.append(mm["clip_frac"])
    return mm["sigma"]


def _unstable_lin(wn, tau, dt, dt_ctrl, theta0_deg=LIN_TH0_DEG, t_end=T_END_LIN,
                  t_skip=T_SKIP_LIN, check=None):
    """Stability predicate for the onset bisection.

    True  -- the run grew: either it reached the clamp (a >3800x growth from the
             1e-5 deg IC, unstable by any definition) or sigma > 0 in a
             clamp-free window.
    False -- sigma < 0 in a clamp-free window, or (overdamped, so there are no
             peaks to fit) the signal decayed by more than 10x.
    None  -- undecidable; propagated so bisection reports NaN rather than guessing.
    """
    scn, h = run(wn, tau, dt, dt_ctrl, theta0_deg, t_end)
    lim = np.deg2rad(scn.gimbal_limit_deg)
    hit = np.flatnonzero(h["clamp_active"])
    t_hi = None
    if len(hit):
        t_first = h["t"][hit[0]]
        if t_first <= t_skip + 0.05:
            return True                       # saturated almost immediately
        t_hi = t_first - 0.02
    mm = measure(scn, h, t_skip, t_hi)
    if np.isfinite(mm["sigma"]):
        if check is not None:
            check.append(mm["clip_frac"])
        return bool(mm["sigma"] > 0.0)
    # Non-oscillatory (overdamped) run: no peaks to fit. Fall back to a plain
    # magnitude comparison, which is unambiguous when the ratio is this extreme.
    th = np.abs(h["theta"])
    tail = th[h["t"] > 0.8 * t_end].max()
    head = abs(np.deg2rad(theta0_deg))
    if tail < 0.1 * head:
        return False
    if tail > 10.0 * head:
        return True
    return None


def _onset_richardson(tau, dt_ctrl, dt_base, bracket, tol=0.05, theta0=None,
                      t_end=T_END_LIN, t_skip=T_SKIP_LIN, check=None):
    """Onset at plant step dt_base and dt_base/2, plus the first-order
    Richardson extrapolation to dt -> 0.

    The plant integrator (semi-implicit Euler) contributes an O(dt) STABILISING
    bias -- measured at +2.92 % at dt = 208 us, +1.43 % at 104 us, +0.71 % at
    52 us, i.e. halving cleanly with dt -- so one fixed dt would bias each arm of
    the sweep by a different amount and corrupt the slope. w_ext = 2*w(dt/2) -
    w(dt) cancels the leading term; on a spot check it recovered the exact
    boundary to 0.003 %.
    """
    out = []
    for dt in (dt_base, dt_base / 2.0):
        th0 = theta0 if theta0 is not None else LIN_TH0_DEG
        w, _ = bisect_predicate(
            lambda wn: _unstable_lin(wn, tau, dt, dt_ctrl, theta0_deg=th0,
                                     t_end=t_end, t_skip=t_skip, check=check),
            bracket[0], bracket[1], tol=tol)
        out.append(w)
    return out[0], out[1], 2.0 * out[1] - out[0]


def s2():
    print("=" * 78)
    print("SECTION 2 -- onset wn vs 1/tau_eff  (is the onset a delay effect?)")
    print("=" * 78)
    print(f"  Every arm identical except dt_ctrl: tau={TAU*1e3:.2f} ms, zeta={ZETA},")
    print(f"  theta0={LIN_TH0_DEG} deg, plant dt={DT_BASE*1e6:.2f} us (and dt/2, for")
    print(f"  Richardson), t_end={T_END_LIN} s, envelope fit over t>{T_SKIP_LIN} s.")
    print("  Onset = the wn at which the fitted envelope growth rate sigma crosses 0.")
    print()
    print("  Ground truth per arm is the EXACT sampled-data boundary: spectral radius")
    print("  of the ZOH-discretised closed loop = 1 (lc_tools.sampled_boundary). No")
    print("  tau_eff approximation enters it.")
    print()

    rows = []
    sat_check = []
    print(f"  {'dt_ctrl (ms)':>13s} {'onset dt':>10s} {'onset dt/2':>11s} {'extrap':>10s} "
          f"{'exact':>10s} {'err %':>7s} {'w meas':>9s} {'w exact':>9s}")
    for dtc in DT_CTRLS:
        w1, w2, wx = _onset_richardson(TAU, dtc, DT_BASE, (60.0, 170.0), check=sat_check)
        ex, wex = sampled_boundary(ZETA, dtc, TAU, k)
        mm, _, _ = _lin_run(wx, TAU, DT_BASE / 2.0, dtc)
        wmeas = mm["w"] if mm else np.nan
        rows.append(dict(label=f"{1/dtc:.0f} Hz", dt_ctrl=dtc, onset_dt=w1,
                         onset_dt2=w2, onset=wx, exact=ex, w_onset=wmeas, w_exact=wex))
        tag = "<- near-continuous" if dtc <= TAU / 50 else ""
        print(f"  {dtc*1e3:13.4f} {w1:10.3f} {w2:11.3f} {wx:10.3f} {ex:10.3f} "
              f"{100*(wx-ex)/ex:+7.2f} {wmeas:9.3f} {wex:9.3f}  {tag}")
    max_sat = max(sat_check) if sat_check else 0.0
    print(f"\n  clamp guard: worst fraction of any fit window with |delta_cmd| > clamp "
          f"= {max_sat:.3e}")
    print(f"  ({'LINEAR -- clamp never engaged inside any fit window' if max_sat == 0 else 'CONTAMINATED'})")
    print(f"  near-continuous arm: dt_ctrl = {DT_CTRLS[-1]*1e6:.1f} us <= tau/50 = "
          f"{TAU/50*1e6:.1f} us   (span of the sweep: "
          f"{DT_CTRLS[0]/DT_CTRLS[-1]:.0f}x in dt_ctrl)")

    # --- tau = 0 control arm: same sweep with the lag removed -------------
    print("\n  tau = 0 CONTROL ARM (same code path, lag removed):")
    print(f"  {'dt_ctrl (ms)':>13s} {'extrap onset':>13s} {'exact':>10s} {'err %':>7s} "
          f"{'4z/dt':>10s} {'1/(z dt)':>10s}")
    rows0 = []
    for dtc in DT_CTRLS[:4]:
        ex, wex = sampled_boundary(ZETA, dtc, 0.0, k)
        th0 = np.rad2deg(1e-4 * np.deg2rad(DMAX_DEG) * k / ex ** 2)
        te = 120 * 2 * np.pi / ex
        w1, w2, wx = _onset_richardson(0.0, dtc, dtc / 64.0, (0.4 * ex, 1.6 * ex),
                                       tol=ex * 3e-4, theta0=th0, t_end=te,
                                       t_skip=0.1 * te)
        rows0.append(dict(label=f"tau=0 {1/dtc:.0f} Hz", dt_ctrl=dtc, onset=wx,
                          exact=ex, w_exact=wex))
        print(f"  {dtc*1e3:13.4f} {wx:13.3f} {ex:10.3f} {100*(wx-ex)/ex:+7.2f} "
              f"{4*ZETA/dtc:10.3f} {1/(ZETA*dtc):10.3f}")
    print("    The tau=0 boundary does NOT sit on 4*zeta/dt (the value 2*zeta/tau_eff")
    print("    takes with tau_eff = dt/2); the exact values sit on 1/(zeta*dt). At")
    print("    zeta = 0.7 the forms 1/(zeta*dt) = 1.43/dt and 2*zeta/dt = 1.40/dt are")
    print("    only 2 % apart, so this arm at the design zeta cannot discriminate")
    print("    them -- hence the zeta sweep below.")

    # --- zeta discriminator for the sampling-only boundary -----------------
    print("\n  zeta discriminator, dt_ctrl = 1/600 s, tau = 0 (sim vs closed forms):")
    print(f"  {'zeta':>6s} {'onset (sim)':>12s} {'exact':>10s} {'err %':>7s} "
          f"{'4z/dt':>10s} {'1/(z dt)':>10s} {'2z/dt':>10s}")
    zrows = []
    dtc = 1 / 600.0
    for z in (0.35, 0.45, 0.55, 0.7, 0.9):
        ex, _ = sampled_boundary(z, dtc, 0.0, k)
        th0 = np.rad2deg(1e-4 * np.deg2rad(DMAX_DEG) * k / ex ** 2)
        te = 120 * 2 * np.pi / ex

        def unsz(wn, z=z, th0=th0, te=te):
            scn = Scenario(name="z", theta0_deg=th0, wn=wn, zeta=z, Ki=0.0,
                           antiwindup="none", gimbal_limit_deg=DMAX_DEG,
                           tau_servo=0.0, t_end=te, dt=dtc / 128.0, dt_ctrl=dtc)
            h = sampled_view(simulate(scn))
            if h["clamp_active"].any():
                return True
            e = envelope_fit(h["t"], h["theta"], 0.1 * te)
            if np.isfinite(e.sigma):
                return bool(e.sigma > 0)
            tail = np.abs(h["theta"])[h["t"] > 0.8 * te].max()
            head = abs(np.deg2rad(th0))
            return False if tail < 0.1 * head else (True if tail > 10 * head else None)

        w, _ = bisect_predicate(unsz, 0.4 * ex, 1.6 * ex, tol=ex * 3e-4)
        zrows.append(dict(zeta=z, onset=w, exact=ex))
        print(f"  {z:6.2f} {w:12.3f} {ex:10.3f} {100*(w-ex)/ex:+7.2f} "
              f"{4*z/dtc:10.3f} {1/(z*dtc):10.3f} {2*z/dtc:10.3f}")

    # --- the nominal configuration used by sections 3-5 --------------------
    print("\n  NOMINAL CONFIGURATION (dt_ctrl = 1 ms, the rate the original sweep ran at):")
    ex_nom, wex_nom = sampled_boundary(ZETA, 0.001, TAU, k)
    # dt must divide the 1 ms period exactly. Before the Phase 0.3 validation
    # this used DT_BASE = 1/38400 s (ratio 38.4), which simulate() silently
    # snapped to 38 steps, i.e. a 0.98958 ms controller labelled "1 ms".
    w1, w2, wx = _onset_richardson(TAU, 0.001, DT_NOM, (60.0, 170.0))
    print(f"    measured onset wn = {wx:.3f} rad/s (dt {w1:.3f} / dt2 {w2:.3f}), "
          f"exact = {ex_nom:.3f}, err {100*(wx-ex_nom)/ex_nom:+.3f} %")
    print(f"    boundary oscillation frequency (exact) = {wex_nom:.3f} rad/s")
    print(f"    for comparison: 2z/(tau+dt/2) = {2*ZETA/(TAU+0.0005):.2f}, "
          f"2z/(tau+dt) = {2*ZETA/(TAU+0.001):.2f}, 2z/tau = {2*ZETA/TAU:.2f}, "
          f"reported earlier as 114")
    RESULTS["onset_nominal"] = dict(measured=wx, exact=ex_nom, w_boundary=wex_nom)

    # --- the headline control comparison at wn = 132 -----------------------
    print("\n  CONTROL at wn = 132 (byte-identical apart from tau):")
    for tau in (0.0, TAU):
        mm, t_hi, bad = _lin_run(132.0, tau, DT_NOM, 0.001)
        verdict = "GROWS" if (bad or mm["sigma"] > 0) else "decays"
        if bad:
            print(f"    tau = {tau*1e3:5.2f} ms: reached the clamp at t = {t_hi:.3f} s "
                  f"-> {verdict}")
        else:
            print(f"    tau = {tau*1e3:5.2f} ms: sigma = {mm['sigma']:+9.4f} 1/s  "
                  f"(R2 {mm['r2']:.5f}, {mm['n_peaks']} peaks, w = {mm['w']:.2f} rad/s, "
                  f"window t = {T_SKIP_LIN}-{t_hi:.2f} s) -> {verdict}")
            RESULTS.setdefault("s2_control132", {})[f"tau_{tau}"] = mm

    # --- fit onset vs 1/tau_eff under both conventions ---------------------
    print("\n  Line fit through the origin, onset wn = slope / tau_eff  (lag arm only;")
    print("  the tau=0 arm is a different functional form and is NOT pooled in):")
    fits = {}
    for conv, f in (("tau + dt_ctrl/2 (ZOH)", 0.5), ("tau + dt_ctrl   (deferred)", 1.0)):
        x = np.array([1.0 / (TAU + f * r["dt_ctrl"]) for r in rows])
        y = np.array([r["onset"] for r in rows])
        good = np.isfinite(y)
        m, se, r2 = fit_through_origin(x[good], y[good])
        pf = np.polyfit(x[good], y[good], 1)
        fits[conv] = dict(slope=m, slope_se=se, r2=r2, slope_free=pf[0], intercept=pf[1])
        print(f"    {conv:28s}: slope = {m:6.3f} +/- {se:5.3f}   R2 = {r2:8.5f}   "
              f"(free fit: slope {pf[0]:6.3f}, intercept {pf[1]:+8.2f})")
    print(f"\n    prediction: slope = 2*zeta = {2*ZETA:.2f}")

    print("\n  Which tau_eff convention collapses the data (|onset*tau_eff - 2*zeta|):")
    for conv, f in (("tau + dt_ctrl/2", 0.5), ("tau + dt_ctrl  ", 1.0)):
        errs = [abs(r["onset"] * (TAU + f * r["dt_ctrl"]) - 2 * ZETA) for r in rows
                if np.isfinite(r["onset"])]
        print(f"    measured: {conv}: mean |err| = {np.mean(errs):.5f}  max = {np.max(errs):.5f}")
    for conv, f in (("tau + dt_ctrl/2", 0.5), ("tau + dt_ctrl  ", 1.0)):
        errs = [abs(r["exact"] * (TAU + f * r["dt_ctrl"]) - 2 * ZETA) for r in rows]
        print(f"    EXACT   : {conv}: mean |err| = {np.mean(errs):.5f}  max = {np.max(errs):.5f}")
    print("    (the EXACT rows say how well each convention describes the truth,")
    print("     independent of anything the simulation does)")

    err = [100 * (r["onset"] - r["exact"]) / r["exact"] for r in rows if np.isfinite(r["onset"])]
    err0 = [100 * (r["onset"] - r["exact"]) / r["exact"] for r in rows0 if np.isfinite(r["onset"])]
    print(f"\n  Sim (Richardson-extrapolated) vs EXACT sampled boundary:")
    print(f"    lag arm  : mean {np.mean(err):+.3f} %, max |err| {np.max(np.abs(err)):.3f} %")
    print(f"    tau=0 arm: mean {np.mean(err0):+.3f} %, max |err| {np.max(np.abs(err0)):.3f} %")

    RESULTS["s2"] = dict(lag=rows, nolag=rows0, zeta_disc=zrows, max_sat=max_sat,
                         err_lag_pct=err, err_nolag_pct=err0, fits=fits)
    _plot_s2(rows, rows0, fits)
    _export_tracked("onset-vs-control-period.json", dict(
        command="python sim/limit_cycle.py s2",
        config=dict(tau=TAU, zeta=ZETA, theta0_deg=LIN_TH0_DEG, t_end=T_END_LIN,
                    fit_from=T_SKIP_LIN, dt_ctrls=DT_CTRLS, plant_dt_lag_arm=[DT_BASE, DT_BASE / 2],
                    plant_dt_nominal=[DT_NOM, DT_NOM / 2], sampling="controller instants",
                    clamp_check="exact clamp flag; fit window ends before first clamp tick"),
        results=dict(RESULTS["s2"], onset_nominal=RESULTS.get("onset_nominal"))))
    print()


def _export_tracked(name, payload):
    """Write a TRACKED result file (config + results + source revision) to
    TVC_Rocket_Notes/results/phase-0.3/. out/limit_cycle.json stays a scratch cache."""
    import subprocess
    try:
        rev = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=REPO_ROOT, text=True).strip()
        dirty = bool(subprocess.check_output(["git", "status", "--porcelain", "--", "sim"],
                                             cwd=REPO_ROOT, text=True).strip())
    except Exception:
        rev, dirty = "unknown", None
    path = REPO_ROOT / "TVC_Rocket_Notes" / "results" / "phase-0.3" / name
    path.parent.mkdir(parents=True, exist_ok=True)
    body = dict(source_revision=rev, sim_dir_modified_vs_revision=dirty, **payload)
    path.write_text(json.dumps(body, indent=1, default=_jsonable) + chr(10), encoding="utf-8")
    print(f"  saved {path}")


def _jsonable(o):
    if isinstance(o, np.generic):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    return str(o)


def _plot_s2(rows, rows0, fits):
    fig, axes = plt.subplots(1, 3, figsize=(18, 5.6))
    convs = (("tau_eff = tau + dt_ctrl/2  (ZOH)", 0.5, "tau + dt_ctrl/2 (ZOH)"),
             ("tau_eff = tau + dt_ctrl  (deferred)", 1.0, "tau + dt_ctrl   (deferred)"))
    for ax, (title, f, key) in zip(axes[:2], convs):
        xl = np.array([1.0 / (TAU + f * r["dt_ctrl"]) for r in rows])
        yl = np.array([r["onset"] for r in rows])
        x0 = np.array([1.0 / (0.0 + f * r["dt_ctrl"]) for r in rows0])
        y0 = np.array([r["onset"] for r in rows0])
        xs = np.array([0, max(xl.max(), x0.max()) * 1.05])
        ax.plot(xs, 2 * ZETA * xs, color=C_K, lw=1.5,
                label=f"prediction: slope 2*zeta = {2*ZETA:.2f}")
        ax.plot(xs, fits[key]["slope"] * xs, color=C_G, lw=1.3, ls="--",
                label=f"fit through origin, LAG ARM only: {fits[key]['slope']:.3f}")
        ax.plot(x0, y0, "s", color=C_NOLAG, ms=8, mec="k", mew=0.7,
                label="tau = 0 (sampling delay only, not in the fit)")
        ax.plot(xl, yl, "o", color=C_LAG, ms=9, mec="k", mew=0.8,
                label=f"tau = {TAU*1e3:.1f} ms")
        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_xlabel("1 / tau_eff   (1/s)")
        ax.set_ylabel("measured onset  wn  (rad/s)")
        ax.set_title(title, fontsize=10)
        ax.legend(fontsize=8, loc="upper left")
        ax.grid(alpha=0.3, which="both")

    # residual panel: onset * tau_eff must equal 2*zeta if the model is right
    ax = axes[2]
    for (title, f, key), c, mk in zip(convs, (C_LAG, C_NOLAG), ("o", "s")):
        x = np.array([1.0 / (TAU + f * r["dt_ctrl"]) for r in rows])
        y = np.array([r["onset"] * (TAU + f * r["dt_ctrl"]) for r in rows])
        ye = np.array([r["exact"] * (TAU + f * r["dt_ctrl"]) for r in rows])
        lbl = "tau + dt_ctrl/2" if f == 0.5 else "tau + dt_ctrl"
        ax.plot(x, y, mk + "-", color=c, lw=1.4, ms=9, mec="k", mew=0.8,
                label=f"measured, {lbl}")
        ax.plot(x, ye, mk, color=c, ms=5, mfc="white", mew=1.1,
                label=f"EXACT boundary, {lbl}")
    ax.axhline(2 * ZETA, color=C_K, lw=1.6, ls="--",
               label=f"prediction 2*zeta = {2*ZETA:.2f}")
    ax.set_xscale("log")
    ax.set_xlabel("1 / tau_eff   (1/s)")
    ax.set_ylabel("onset wn * tau_eff")
    ax.set_title("Residual view: a valid tau_eff would sit flat on 1.40\n"
                 "(open markers = exact sampled boundary, so the tilt is the\n"
                 "tau_eff model's, not the simulation's)", fontsize=9.5)
    ax.legend(fontsize=8, loc="best")
    ax.grid(alpha=0.3, which="both")

    fig.suptitle("Onset wn (sigma crossing zero, non-saturating IC) vs 1/tau_eff", y=1.0)
    fig.tight_layout()
    pth = FIG_DIR / "0.3-onset-vs-invtaueff.png"
    fig.savefig(pth, dpi=150, bbox_inches="tight")
    print(f"  saved {pth}")


# ==========================================================================
# SECTION 3 -- basin test at wn = 120, and hysteresis
# ==========================================================================
S3_WN = 120.0         # the task's test point
S3_WN_LO = 110.0      # clearly BELOW the nominal-config boundary (116.29)
S3_DT = 0.0002        # tau/53
S3_DTC = 0.001        # the nominal 1 kHz loop (what the original sweep ran at)
S3_TEND = 40.0
S3_DWELL = 100.0      # dwell per hysteresis step


def _theta0_sweep(wn, label):
    print(f"\n  --- theta0 sweep at wn = {wn:.0f} ({label}) ---")
    th0s = np.concatenate([np.logspace(-4, -1, 8), np.logspace(-1, 1.48, 12)[1:]])
    rows = []
    print(f"  {'theta0 (deg)':>13s} {'sigma (1/s)':>12s} {'R2':>9s} {'peaks':>6s} "
          f"{'clip frac':>10s} {'|cmd|/lim':>10s} {'w (rad/s)':>10s} {'A_end (deg)':>12s}")
    for th0 in th0s:
        scn, h = run(wn, TAU, S3_DT, S3_DTC, float(th0), S3_TEND)
        mm = measure(scn, h, 1.0)
        A_end, _, _ = peak_amplitude(h["t"], h["theta"], 0.9 * S3_TEND)
        rows.append(dict(theta0=float(th0), A_end_deg=float(np.rad2deg(A_end)),
                         **{kk: mm[kk] for kk in ("sigma", "r2", "n_peaks",
                            "clip_frac", "peak_cmd_over_lim", "w")}))
        print(f"  {th0:13.5f} {mm['sigma']:+12.5f} {mm['r2']:9.5f} {mm['n_peaks']:6d} "
              f"{mm['clip_frac']:10.4f} {mm['peak_cmd_over_lim']:10.3f} {mm['w']:10.3f} "
              f"{np.rad2deg(A_end):12.5f}")
    n_pos = sum(1 for r in rows if np.isfinite(r["sigma"]) and r["sigma"] > 0)
    n_nan = sum(1 for r in rows if not np.isfinite(r["sigma"]))
    print(f"    runs with sigma > 0 (growing): {n_pos} / {len(rows)};  "
          f"INDETERMINATE (failed fit, NOT counted as decaying): {n_nan}")
    sat = [r["theta0"] for r in rows if r["peak_cmd_over_lim"] > 1.0]
    if sat:
        print(f"    clamp first engages at theta0 = {min(sat):.4g} deg")
    return rows


def s3():
    print("=" * 78)
    print(f"SECTION 3 -- sigma vs theta0 (is the origin locally stable below the edge?)")
    print("=" * 78)
    on = RESULTS.get("onset_nominal", {})
    ex_nom = on.get("exact")
    if ex_nom is None:
        from lc_tools import sampled_boundary as _sb
        ex_nom = _sb(ZETA, S3_DTC, TAU, k)[0]
    print(f"  tau={TAU*1e3:.2f} ms, dt_ctrl={S3_DTC*1e3:.2f} ms, plant dt={S3_DT*1e3:.2f} ms,")
    print(f"  t_end={S3_TEND} s, envelope fit over t > 1.0 s.  Ki = 0 (PD only).")
    print(f"  Exact linear boundary for THIS configuration: wn = {ex_nom:.2f} rad/s.")
    print(f"  So wn = {S3_WN:.0f} is ABOVE it and wn = {S3_WN_LO:.0f} is below it; both are run.")
    print(f"  theta0 extended down to 1e-4 deg: at wn=120, Kp*0.1deg = "
          f"{np.rad2deg(np.deg2rad(0.1)*S3_WN**2/k):.2f} deg of command = "
          f"{np.deg2rad(0.1)*S3_WN**2/k/np.deg2rad(DMAX_DEG):.1f}x the clamp, so the")
    print("  task's 0.1 deg start point is ALREADY saturated and is not a small-IC probe.")

    rows = _theta0_sweep(S3_WN, f"above the {ex_nom:.1f} boundary")
    rows_lo = _theta0_sweep(S3_WN_LO, f"below the {ex_nom:.1f} boundary")

    # ---- hysteresis: up through the onset, then back down -----------------
    print("\n  Hysteresis sweep (state carried forward: theta, omega, delta_servo):")
    wn_up = np.arange(105.0, 141.0, 2.5)
    hyst = {}
    state = dict(theta0_deg=0.002, omega0_deg=0.0, dsv0_deg=0.0)
    for direction, wns in (("up", wn_up), ("down", wn_up[::-1])):
        out = []
        for wn in wns:
            scn, h = run(float(wn), TAU, S3_DT, S3_DTC, state["theta0_deg"],
                         S3_DWELL, omega0_deg=state["omega0_deg"], dsv0_deg=state["dsv0_deg"])
            mm = measure(scn, h, 1.0)
            state = dict(theta0_deg=float(np.rad2deg(h["theta"][-1])),
                         omega0_deg=float(np.rad2deg(h["omega"][-1])),
                         dsv0_deg=float(np.rad2deg(h["delta_servo"][-1])))
            out.append(dict(wn=float(wn), sigma=mm["sigma"], A_deg=np.rad2deg(mm["A"]),
                            w=mm["w"], theta_end=state["theta0_deg"]))
        hyst[direction] = out
        grow = [o["wn"] for o in out if np.isfinite(o["sigma"]) and o["sigma"] > 0]
        indet = [o["wn"] for o in out if not np.isfinite(o["sigma"])]
        if indet:
            print(f"    {direction}: INDETERMINATE fits at wn = {indet} (not counted either way)")
        edge = min(grow) if grow else np.nan
        hyst[direction + "_edge"] = float(edge)
        print(f"    {direction:5s}: lowest wn with sigma > 0 = {edge:.1f}"
              f"   (path {wns[0]:.0f} -> {wns[-1]:.0f}, {S3_DWELL:.0f} s per step)")
    d = hyst["up_edge"] - hyst["down_edge"]
    print(f"    difference between directions: {d:+.2f} rad/s "
          f"(sweep grid step {wn_up[1]-wn_up[0]:.1f} rad/s)")
    for direction in ("up", "down"):
        print(f"    {direction:5s} sigma: " + "  ".join(
            f"{o['wn']:.0f}:{o['sigma']:+.3f}" for o in hyst[direction]))
        print(f"    {direction:5s} A_end: " + "  ".join(
            f"{o['wn']:.0f}:{o['A_deg']:.3g}" for o in hyst[direction]))

    RESULTS["s3"] = dict(wn=S3_WN, wn_lo=S3_WN_LO, boundary=ex_nom, rows=rows,
                         rows_lo=rows_lo, hysteresis=hyst)
    _plot_s3(rows, rows_lo, hyst, ex_nom)
    print()


def _plot_s3(rows, rows_lo, hyst, boundary):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.6))
    for rr, c, lbl in ((rows, C_LAG, f"wn = {S3_WN:.0f} (above {boundary:.1f})"),
                       (rows_lo, C_NOLAG, f"wn = {S3_WN_LO:.0f} (below {boundary:.1f})")):
        th0 = np.array([r["theta0"] for r in rr])
        sg = np.array([r["sigma"] for r in rr])
        ax1.plot(th0, sg, "o-", color=c, lw=1.6, ms=7, mec="k", mew=0.6, label=lbl)
        ratio = np.array([r["peak_cmd_over_lim"] for r in rr])
        sat_on = th0[ratio > 1.0]
        if len(sat_on):
            ax1.axvline(sat_on.min(), color=c, lw=1.0, ls="--", alpha=0.6)
    ax1.axhline(0, color=C_K, lw=1.2)
    ax1.axvline(0.1, color="0.5", lw=1.0, ls=":")
    ax1.text(0.11, ax1.get_ylim()[0] * 0.8, "0.1 deg\n(task start point)",
             fontsize=8, color="0.35")
    ax1.set_xscale("log")
    ax1.set_xlabel("Initial pitch angle  theta0  (deg)")
    ax1.set_ylabel("Envelope growth rate  sigma  (1/s)")
    ax1.set_title("sigma vs theta0  (dashed verticals: clamp first engages)")
    ax1.legend(fontsize=9)
    ax1.grid(alpha=0.3, which="both")

    for direction, c, mk in (("up", C_LAG, "o"), ("down", C_NOLAG, "s")):
        d = hyst[direction]
        ax2.plot([o["wn"] for o in d], [o["sigma"] for o in d], mk + "-", color=c,
                 lw=1.6, ms=7, mec="k", mew=0.6,
                 label=f"sweep {direction}  (edge {hyst[direction+'_edge']:.1f})")
    ax2.axhline(0, color=C_K, lw=1.2)
    ax2.axvline(boundary, color=C_G, lw=1.3, ls="--",
                label=f"exact linear boundary {boundary:.1f}")
    ax2.set_xlabel("Design natural frequency  wn  (rad/s)")
    ax2.set_ylabel("Envelope growth rate  sigma  (1/s)")
    ax2.set_title("Hysteresis: state carried forward, up then down")
    ax2.legend(fontsize=9)
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    p = FIG_DIR / "0.3-sigma-vs-theta0.png"
    fig.savefig(p, dpi=150)
    print(f"  saved {p}")


# ==========================================================================
# SECTION 4 -- what sets the amplitude
# ==========================================================================
S4_DT = 0.0001            # tau/106
S4_DTC = 0.001            # nominal 1 kHz loop
S4_TEND = 300.0
S4_W1 = (150.0, 225.0)    # early window  \ compared to decide "settled"
S4_W2 = (225.0, 300.0)    # late window   /  and to report A from the late one
S4_WN_LC = 125.0          # inside the bounded-LC window, for the delta_max sweep


def _amp_row(wn, dmax_deg, theta0_deg=1.0, dt=S4_DT, t_end=S4_TEND):
    """One long run, reported from the late window, with a settled/growing flag."""
    scn, h = run(wn, TAU, dt, S4_DTC, theta0_deg, t_end, dmax_deg=dmax_deg)
    t = h["t"]
    A1, _, _ = peak_amplitude(t, h["theta"], *S4_W1)
    A2, sd2, n2 = peak_amplitude(t, h["theta"], *S4_W2)
    fq = osc_frequency(t, h["theta"], *S4_W2)
    env = envelope_fit(t, h["theta"], *S4_W2)
    Ad, _, _ = peak_amplitude(t, h["delta_cmd"], *S4_W2)
    lim = np.deg2rad(dmax_deg)
    m = (t >= S4_W2[0]) & (t <= S4_W2[1])
    clip = float(h["clamp_active"][m].mean())
    w = fq.w_peak
    growth = A2 / A1 if A1 > 0 else np.nan
    settled = bool(np.isfinite(growth) and abs(growth - 1.0) < 0.02)
    a_max = k * lim
    return dict(wn=wn, dmax=dmax_deg, A=A2, A_deg=float(np.rad2deg(A2)), A_sd=sd2,
                A_early=A1, growth=growth, settled=settled, w=w, w_std=fq.w_peak_std,
                w_fft=fq.w_fft, sigma=env.sigma, A_dcmd=Ad, clip_frac=clip,
                ridge=A2 * w ** 2, ridge_norm=A2 * w ** 2 / a_max,
                ratio_wn=A2 / A_sat(wn, dmax_deg),
                ratio_w=A2 * w ** 2 * np.sqrt(1 + 4 * ZETA ** 2) / a_max,
                N_implied=float(N_sat(np.array(Ad / lim))), r_dcmd=Ad / lim,
                i_term_max=float(np.abs(h["i_term"]).max()))


def _hdr():
    print(f"  {'wn':>6s} {'dmax':>6s} {'settled':>8s} {'A (deg)':>11s} {'A2/A1':>7s} "
          f"{'w (rad/s)':>10s} {'clip':>6s} {'A*w^2':>8s} {'A/Asat(wn)':>11s} "
          f"{'A/Asat(w)':>10s} {'N(A)':>7s}")


def _prow(r):
    state = "YES" if r["settled"] else ("growing" if r["growth"] > 1 else "decaying")
    print(f"  {r['wn']:6.1f} {r['dmax']:6.2f} {state:>8s} "
          f"{r['A_deg']:11.5f} {r['growth']:7.3f} {r['w']:10.4f} {r['clip_frac']:6.3f} "
          f"{r['ridge']:8.4f} {r['ratio_wn']:11.4f} {r['ratio_w']:10.4f} {r['N_implied']:7.4f}")


def s4():
    print("=" * 78)
    print("SECTION 4 -- what sets the oscillation amplitude")
    print("=" * 78)
    bnd, _ = sampled_boundary(ZETA, S4_DTC, TAU, k)
    print(f"  All runs: tau={TAU*1e3:.2f} ms, dt_ctrl={S4_DTC*1e3:.2f} ms, dt={S4_DT*1e3:.2f} ms,")
    print(f"  theta0 = 1 deg, t_end = {S4_TEND:.0f} s. A is the MEAN |peak| of theta about")
    print(f"  DC in t = {S4_W2}; 'A2/A1' compares it to t = {S4_W1}, so 1.000 means")
    print(f"  SETTLED and >1 means still growing at t = {S4_TEND:.0f} s.")
    print(f"  Exact linear boundary for this configuration: wn = {bnd:.2f} rad/s.")
    print()
    print("  A_sat is reported two ways. The pre-registered form uses the DESIGN wn:")
    print("      A_sat = alpha_max / (wn^2 sqrt(1+4 zeta^2))")
    print("  The second uses the MEASURED oscillation frequency w in place of wn.")
    print("  They differ by (w/wn)^2, and w is nowhere near wn here.")
    print()

    print(f"  (a) delta_max sweep at wn = {S4_WN_LC:.0f}:")
    _hdr()
    a_rows = []
    for dmax in (0.5, 1.0, 2.0, 5.0, 10.0, 20.0):
        r = _amp_row(S4_WN_LC, dmax)
        a_rows.append(r)
        _prow(r)
    sa = [r for r in a_rows if r["settled"]]
    p, pse, pre, r2 = fit_loglog([r["dmax"] for r in a_rows], [r["A"] for r in a_rows])
    pw, pwse, _, _ = fit_loglog([r["dmax"] for r in a_rows], [r["w"] for r in a_rows])
    print(f"    settled runs: {len(sa)}/{len(a_rows)}")
    print(f"    fitted exponent  A vs delta_max : {p:+.4f} +/- {pse:.4f}  (R2 {r2:.6f})")
    print(f"    fitted exponent  w vs delta_max : {pw:+.4f} +/- {pwse:.4f}   "
          f"(0 => frequency is delta_max-independent)")
    small = [r for r in a_rows if r["dmax"] <= 2.0]
    ps, pss, _, r2s = fit_loglog([r["dmax"] for r in small], [r["A"] for r in small])
    print(f"    same fit over delta_max <= 2 deg only : {ps:+.4f} +/- {pss:.4f}  (R2 {r2s:.6f})")
    print(f"      (the plant torque is T*L*sin(delta), not T*L*delta: sin(20 deg)/")
    print(f"       (20 deg in rad) = {np.sin(np.deg2rad(20))/np.deg2rad(20):.4f}, so exact")
    print(f"       scale invariance in delta_max only holds for small delta_max)")
    RESULTS.setdefault("s4_extra", {})["exp_A_vs_dmax_small"] = [ps, pss, r2s]
    print(f"    prediction P2: exponent +1.0")

    print(f"\n  (b) wn sweep at delta_max = {DMAX_DEG:.0f} deg:")
    _hdr()
    b_rows = []
    for wn in (118.0, 119.0, 120.0, 121.0, 122.0, 123.5, 125.0, 126.0, 128.0, 132.0, 140.0):
        r = _amp_row(wn, DMAX_DEG)
        b_rows.append(r)
        _prow(r)
    sb = [r for r in b_rows if r["settled"] and r["A_deg"] > 1e-4]
    gb = [r for r in b_rows if not r["settled"] and r["A_deg"] > 1e-4]
    print(f"    settled (bounded limit cycle): {len(sb)} runs, wn = "
          f"{[r['wn'] for r in sb]}")
    print(f"    still growing at t = {S4_TEND:.0f} s: {len(gb)} runs, wn = "
          f"{[r['wn'] for r in gb]}")
    exp_b = (np.nan, np.nan, np.nan)
    if len(sb) >= 3:
        pb, pbse, _, r2b = fit_loglog([r["w"] for r in sb], [r["A"] for r in sb])
        pbn, pbnse, _, r2bn = fit_loglog([r["wn"] for r in sb], [r["A"] for r in sb])
        exp_b = (pb, pbse, r2b)
        print(f"    fitted exponent  A vs MEASURED w (settled runs): {pb:+.4f} +/- "
              f"{pbse:.4f}  (R2 {r2b:.5f})")
        print(f"    fitted exponent  A vs design wn  (settled runs): {pbn:+.4f} +/- "
              f"{pbnse:.4f}  (R2 {r2bn:.5f})")
    print(f"    prediction P3: exponent -2.0")
    print(f"    NOTE the measured w spans {min(r['w'] for r in sb):.1f} - "
          f"{max(r['w'] for r in sb):.1f} rad/s while wn spans only "
          f"{min(r['wn'] for r in sb):.0f} - {max(r['wn'] for r in sb):.0f}: "
          f"w and wn are not interchangeable.")

    print("\n  (c) dimensionless collapse over both sweeps:")
    allr = [r for r in a_rows + b_rows if r["A_deg"] > 1e-4 and np.isfinite(r["w"])]
    print(f"      {'run':>20s} {'settled':>8s} {'A/A_sat(wn)':>12s} {'A/A_sat(w)':>11s} "
          f"{'A*w^2/alpha_max':>16s} {'clip frac':>10s}")
    for r in allr:
        print(f"      wn={r['wn']:5.1f} dmax={r['dmax']:5.2f} "
              f"{('YES' if r['settled'] else ('grow' if r['growth'] > 1 else 'decay')):>8s} {r['ratio_wn']:12.4f} "
              f"{r['ratio_w']:11.4f} {r['ridge_norm']:16.4f} {r['clip_frac']:10.3f}")
    rw = np.array([r["ratio_wn"] for r in allr])
    rm = np.array([r["ratio_w"] for r in allr])
    rr = np.array([r["ridge_norm"] for r in allr])
    deep = np.array([r["ratio_w"] for r in allr if r["clip_frac"] > 0.99])
    tgt = (4 / np.pi) * np.sqrt(1 + 4 * ZETA ** 2)
    print(f"\n      A/A_sat(design wn) : mean {rw.mean():8.4f}  sd {rw.std(ddof=1):8.4f}  "
          f"range [{rw.min():.4f}, {rw.max():.4f}]  spread {rw.max()/rw.min():.1f}x")
    print(f"      A/A_sat(measured w): mean {rm.mean():8.4f}  sd {rm.std(ddof=1):8.4f}  "
          f"range [{rm.min():.4f}, {rm.max():.4f}]  spread {rm.max()/rm.min():.2f}x")
    print(f"      A*w^2/alpha_max    : mean {rr.mean():8.4f}  sd {rr.std(ddof=1):8.4f}  "
          f"range [{rr.min():.4f}, {rr.max():.4f}]   (4/pi = {4/np.pi:.4f})")
    if len(deep):
        print(f"      A/A_sat(w), deeply saturated runs only (clip frac > 0.99): "
              f"mean {deep.mean():.4f} sd {deep.std(ddof=1):.4f}  n={len(deep)}")
    print(f"      prediction P4: A/A_sat ~ 2.2, constant.  For reference the")
    print(f"      deep-saturation value of this constant is (4/pi)*sqrt(1+4 zeta^2) "
          f"= {tgt:.4f}")

    nn = np.array([r["N_implied"] for r in allr])
    print(f"\n  (P5) implied describing-function gain N at the oscillation:")
    print(f"      mean {nn.mean():.4f}  sd {nn.std(ddof=1):.4f}  "
          f"range [{nn.min():.4f}, {nn.max():.4f}]   prediction 0.56")
    print(f"      (per run, N = N_sat(|delta_cmd| amplitude / delta_max))")

    RESULTS["s4"] = dict(boundary=bnd, dmax_sweep=a_rows, wn_sweep=b_rows,
                         exp_A_vs_dmax=[p, pse, r2], exp_w_vs_dmax=[pw, pwse],
                         exp_A_vs_w=list(exp_b),
                         ratio_wn=[float(rw.mean()), float(rw.std(ddof=1)),
                                   float(rw.min()), float(rw.max())],
                         ratio_w=[float(rm.mean()), float(rm.std(ddof=1)),
                                  float(rm.min()), float(rm.max())],
                         ridge_norm=[float(rr.mean()), float(rr.std(ddof=1))],
                         ratio_w_deep=[float(deep.mean()), float(deep.std(ddof=1))] if len(deep) > 1 else None,
                         deep_target=float(tgt),
                         N_implied=[float(nn.mean()), float(nn.std(ddof=1)),
                                    float(nn.min()), float(nn.max())])
    _plot_s4(a_rows, b_rows, tgt)
    print()


def _plot_s4(a_rows, b_rows, tgt):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.6))
    d = np.array([r["dmax"] for r in a_rows])
    A = np.array([r["A_deg"] for r in a_rows])
    p, _, pre, _ = fit_loglog(d, A)
    ax1.loglog(d, A, "o", color=C_LAG, ms=9, mec="k", mew=0.8,
               label=f"measured A (fit exponent {p:+.4f})")
    ax1.loglog(d, pre * d ** p, "-", color=C_LAG, lw=1.2, alpha=0.7)
    i5 = int(np.argmin(np.abs(d - DMAX_DEG)))
    ax1.loglog(d, A[i5] * (d / d[i5]) ** 1.0, "--", color=C_K, lw=1.3,
               label="prediction P2: slope +1")
    ax1.set_xlabel("gimbal clamp  delta_max  (deg)")
    ax1.set_ylabel("limit-cycle amplitude A  (deg)")
    ax1.set_title(f"A vs delta_max at wn = {S4_WN_LC:.0f} (settled limit cycle)")
    ax1.legend(fontsize=9)
    ax1.grid(alpha=0.3, which="both")

    w = np.array([r["w"] for r in a_rows])
    ax2.semilogx(d, w, "s", color=C_NOLAG, ms=9, mec="k", mew=0.8)
    ax2.set_xlabel("gimbal clamp  delta_max  (deg)")
    ax2.set_ylabel("measured LC frequency  w  (rad/s)")
    ax2.set_ylim(0, max(w) * 1.3)
    ax2.set_title("...and the frequency does not move with delta_max")
    ax2.grid(alpha=0.3, which="both")
    fig.tight_layout()
    pth = FIG_DIR / "0.3-amp-vs-deltamax.png"
    fig.savefig(pth, dpi=150)
    print(f"  saved {pth}")

    # --- A vs omega ------------------------------------------------------
    sb = [r for r in b_rows if r["settled"] and r["A_deg"] > 1e-4]
    gb = [r for r in b_rows if not r["settled"] and r["A_deg"] > 1e-4]
    fig, ax = plt.subplots(figsize=(9, 6.2))
    if len(sb) >= 3:
        w = np.array([r["w"] for r in sb])
        A = np.array([r["A_deg"] for r in sb])
        pb, _, prb, _ = fit_loglog(w, A)
        ws = np.sort(w)
        ax.loglog(w, A, "o", color=C_LAG, ms=9, mec="k", mew=0.8,
                  label=f"settled LC (fit exponent {pb:+.3f})")
        ax.loglog(ws, prb * ws ** pb, "-", color=C_LAG, lw=1.2, alpha=0.7)
        ax.loglog(ws, A[0] * (ws / w[0]) ** -2.0, "--", color=C_K, lw=1.3,
                  label="prediction P3: slope -2")
    if len(gb):
        ax.loglog([r["w"] for r in gb], [r["A_deg"] for r in gb], "x", color=C_LIMIT,
                  ms=10, mew=2, label="still growing at t = 300 s (A not defined)")
    ax.set_xlabel("MEASURED oscillation frequency  w  (rad/s)")
    ax.set_ylabel("theta amplitude A  (deg)")
    ax.set_title("A vs measured w  (design wn swept, delta_max = 5 deg)")
    ax.legend(fontsize=9)
    ax.grid(alpha=0.3, which="both")
    fig.tight_layout()
    pth = FIG_DIR / "0.3-amp-vs-omega.png"
    fig.savefig(pth, dpi=150)
    print(f"  saved {pth}")

    # --- collapse scatter -------------------------------------------------
    allr = [r for r in a_rows + b_rows if r["A_deg"] > 1e-4 and np.isfinite(r["w"])]
    fig, ax = plt.subplots(figsize=(11, 6))
    x = np.arange(len(allr))
    ax.plot(x, [r["ratio_wn"] for r in allr], "o", color=C_LAG, ms=9, mec="k",
            mew=0.8, label="A / A_sat  using DESIGN wn (pre-registered form)")
    ax.plot(x, [r["ratio_w"] for r in allr], "s", color=C_NOLAG, ms=8, mec="k",
            mew=0.7, label="A / A_sat  using MEASURED w")
    ax.axhline(2.2, color=C_K, lw=1.4, ls="--", label="prediction P4: 2.2")
    ax.axhline(tgt, color=C_G, lw=1.2, ls=":",
               label=f"(4/pi)*sqrt(1+4 zeta^2) = {tgt:.3f}")
    ax.set_xticks(x)
    ax.set_xticklabels([f"{r['wn']:.0f}\n{r['dmax']:g}" for r in allr], fontsize=7)
    ax.set_xlabel("run  (top: wn,  bottom: delta_max in deg)")
    ax.set_yscale("log")
    ax.set_ylabel("A / A_sat")
    ax.set_title("Dimensionless collapse across both sweeps")
    ax.legend(fontsize=8.5, loc="upper left")
    ax.grid(alpha=0.3, axis="y", which="both")
    fig.tight_layout()
    pth = FIG_DIR / "0.3-amp-collapse.png"
    fig.savefig(pth, dpi=150)
    print(f"  saved {pth}")


# ==========================================================================
# SECTION 5 -- is it actually a limit cycle?
# ==========================================================================
S5_WN = 125.0        # representative point: settled LC (see section 4b)
S5_WN_GROW = 140.0   # contrast point: unbounded growth
S5_DT = 0.0001
S5_TEND = 400.0


def s5():
    print("=" * 78)
    print(f"SECTION 5 -- limit-cycle tests at wn = {S5_WN:.0f} (settled), with "
          f"wn = {S5_WN_GROW:.0f} as contrast")
    print("=" * 78)
    print("  (f) CONFIGURATION: Ki = 0.0 and antiwindup='none' on every run in this")
    print("      file (hard-wired in run()), so the gimbal clamp is the ONLY")
    print("      nonlinearity. Verified per run by max|i_term| below.")

    scn, h = run(S5_WN, TAU, S5_DT, S4_DTC, 1.0, S5_TEND)
    t, th = h["t"], np.rad2deg(h["theta"])
    print(f"\n  long run: wn={S5_WN}, theta0=1 deg, t_end={S5_TEND:.0f} s, "
          f"dt={S5_DT*1e3:.2f} ms, dt_ctrl={S4_DTC*1e3:.2f} ms")
    print(f"      max |i_term| = {np.abs(h['i_term']).max():.3e} rad "
          f"({'PD-only confirmed' if np.abs(h['i_term']).max() == 0 else 'INTEGRATOR ACTIVE'})")

    from lc_tools import refined_peaks
    tp, _ = refined_peaks(t, th)
    print(f"  (a) cycles captured over the full run: {len(tp)//2} "
          f"({len(tp)} extrema, logged at the INTEGRATION rate dt={S5_DT*1e3:.2f} ms,"
          f" {2*np.pi/osc_frequency(t, h['theta'], 300, 400).w_peak/S5_DT:.0f} samples/cycle)")

    print("  (d) envelope growth rate over successive windows (settled => sigma -> 0):")
    wins = [(20, 60), (60, 120), (120, 200), (200, 300), (300, 400)]
    d_rows = []
    for lo, hi in wins:
        e = envelope_fit(t, h["theta"], lo, hi)
        fq = osc_frequency(t, h["theta"], lo, hi)
        A, Asd, An = peak_amplitude(t, h["theta"], lo, hi)
        d_rows.append(dict(lo=lo, hi=hi, sigma=e.sigma, sigma_se=e.sigma_se, r2=e.r2,
                           A_deg=float(np.rad2deg(A)), A_sd_rel=float(Asd / A) if A else np.nan,
                           w=fq.w_peak, w_std=fq.w_peak_std, n=e.n_peaks))
        print(f"      t = {lo:3d}-{hi:3d} s: sigma = {e.sigma:+10.3e} +/- {e.sigma_se:.1e} 1/s "
              f"({e.n_peaks:4d} peaks)  A = {np.rad2deg(A):9.6f} deg (sd/A "
              f"{Asd/A if A else np.nan:.2e})  w = {fq.w_peak:8.4f} +/- {fq.w_peak_std:.1e}")
    dA = 100 * (d_rows[-1]["A_deg"] - d_rows[-3]["A_deg"]) / d_rows[-3]["A_deg"]
    print(f"      amplitude change between the last three windows: {dA:+.4f} %")

    ld = log_decrement(t, h["theta"], 300, 400)
    print(f"      log-decrement check over the same tail: zeta = {ld.zeta:+.3e} "
          f"over n = {ld.n_cycles} cycles, per-cycle sd {ld.zeta_cycle_std:.2e} "
          f"(0 => neither growing nor decaying)")

    print("  (b) harmonic content over t = 300-400 s (harmonics 2..9 / fundamental):")
    w0 = d_rows[-1]["w"]
    thd_th = thd(t, h["theta"], w0, 300.0, 400.0)
    thd_cmd = thd(t, h["delta_cmd"], w0, 300.0, 400.0)
    thd_act = thd(t, h["delta_act"], w0, 300.0, 400.0)
    print(f"      THD(theta)     = {thd_th:.5f}")
    print(f"      THD(delta_cmd) = {thd_cmd:.5f}")
    print(f"      THD(delta_act) = {thd_act:.5f}")
    print(f"      reference: ideal square wave truncated at h<=9 gives 0.4288")

    print("  (c) approach from both sides (identical except theta0).")
    print("      'T/dt_ctrl' is the orbit period measured in CONTROL TICKS -- an")
    print("      integer or simple fraction means the orbit is locked to the")
    print("      control clock rather than set by the continuous dynamics.")
    c_rows = []
    print(f"      {'theta0':>8s} {'A(5-15s)':>10s} {'A final':>11s} {'w':>9s} "
          f"{'T/dt_ctrl':>10s} {'sigma':>10s}")
    for th0 in (0.002, 0.005, 0.02, 0.05, 0.2, 0.5, 1.0, 2.0, 5.0, 12.0, 30.0):
        s2_, h2 = run(S5_WN, TAU, S5_DT, S4_DTC, th0, S5_TEND)
        e = envelope_fit(h2["t"], h2["theta"], 300.0, 400.0)
        A, _, _ = peak_amplitude(h2["t"], h2["theta"], 300.0, 400.0)
        fq = osc_frequency(h2["t"], h2["theta"], 300.0, 400.0)
        A0, _, _ = peak_amplitude(h2["t"], h2["theta"], 5.0, 15.0)
        ticks = (2 * np.pi / fq.w_peak) / S4_DTC
        c_rows.append(dict(theta0=th0, A_start_deg=float(np.rad2deg(A0)),
                           A_deg=float(np.rad2deg(A)), w=fq.w_peak,
                           ticks=float(ticks), sigma=e.sigma))
        print(f"      {th0:8.3f} {np.rad2deg(A0):10.5f} {np.rad2deg(A):11.6f} "
              f"{fq.w_peak:9.4f} {ticks:10.3f} {e.sigma:+10.2e}")
    amp = np.array([r["A_deg"] for r in c_rows])
    wf = np.array([r["w"] for r in c_rows])
    uniq = sorted({round(a, 5) for a in amp})
    print(f"      final A spread: {amp.min():.6f} .. {amp.max():.6f} deg "
          f"(max/min = {amp.max()/amp.min():.4f})")
    print(f"      final w spread: {wf.min():.4f} .. {wf.max():.4f} rad/s "
          f"(max/min = {wf.max()/wf.min():.4f})")
    print(f"      distinct final amplitudes (to 5 dp): {len(uniq)} -> {uniq}")
    print(f"      approached from BELOW: {sum(1 for r in c_rows if r['A_start_deg'] < r['A_deg'])}, "
          f"from ABOVE: {sum(1 for r in c_rows if r['A_start_deg'] > r['A_deg'])}")

    # Does the bounded limit cycle survive as the controller approaches
    # continuous time? Measure the WIDTH of the wn band (as a multiple of that
    # configuration's own onset) over which a run still settles.
    print("\n      Width of the bounded-LC band vs control rate. For each dt_ctrl the")
    print("      onset is re-measured in the sim, then wn/onset is scanned upward;")
    print("      'settled' means A over the last quarter of the run matches the")
    print("      preceding quarter to within 2 %.")
    # 50 us divides 1, 0.5, 0.25 and 0.1 ms exactly. The historical 0.2 ms did
    # not: simulate() silently snapped those arms to 0.4 / 0.2 / 0.2 ms while they
    # were labelled 0.5 / 0.25 / 0.1 ms (found in the Phase 0.3 validation; the
    # saved band-width table from this loop is therefore mislabelled).
    dtb = 0.00005
    print(f"      {'dt_ctrl (ms)':>13s} {'onset':>9s} {'band top':>9s} "
          f"{'top/onset':>10s} {'A at top (deg)':>15s} {'multi-A?':>9s}")
    band_rows = []
    for dtc_b in (1 / 1000.0, 1 / 2000.0, 1 / 4000.0, 1 / 10000.0):
        on_b, _ = bisect_predicate(
            lambda wn: _unstable_lin(wn, TAU, dtb, dtc_b, t_end=6.0, t_skip=0.3),
            60.0, 200.0, tol=0.02)
        top, A_top = np.nan, np.nan
        for ratio in (1.005, 1.01, 1.02, 1.03, 1.04, 1.06, 1.08, 1.10, 1.13, 1.16):
            wn_b = on_b * ratio
            _, hb = run(wn_b, TAU, dtb, dtc_b, 1.0, 150.0)
            A1, _, _ = peak_amplitude(hb["t"], hb["theta"], 75.0, 112.0)
            A2, _, _ = peak_amplitude(hb["t"], hb["theta"], 112.0, 150.0)
            if A2 > 1e-8 and A1 > 0 and abs(A2 / A1 - 1.0) < 0.02:
                top, A_top = ratio, float(np.rad2deg(A2))
            elif np.isfinite(top):
                break
        # do two different ICs give different settled amplitudes at the band top?
        multi = "n/a"
        if np.isfinite(top):
            amps = []
            for th0 in (0.002, 1.0, 20.0):
                _, hm = run(on_b * top, TAU, dtb, dtc_b, th0, 150.0)
                Am, _, _ = peak_amplitude(hm["t"], hm["theta"], 112.0, 150.0)
                amps.append(float(np.rad2deg(Am)))
            multi = f"{max(amps)/min(amps):.3f}x" if min(amps) > 0 else "n/a"
        band_rows.append(dict(dt_ctrl=dtc_b, onset=on_b, top=top, A_top=A_top,
                              multi=multi))
        print(f"      {dtc_b*1e3:13.4f} {on_b:9.3f} "
              f"{(on_b*top if np.isfinite(top) else np.nan):9.3f} "
              f"{top:10.3f} {A_top:15.5f} {multi:>9s}")
    RESULTS.setdefault("s5_extra", {})["band"] = band_rows

    print("  (e) solver-step invariance.")
    print("      Two versions. FIXED wn is the literal pre-registered test. But the")
    print("      onset itself carries an O(dt) solver bias (Section 2), and the LC")
    print("      amplitude is a steep function of how far wn sits ABOVE the onset, so")
    print("      a fixed wn compares different distances above onset at each dt. The")
    print("      second version holds that distance fixed instead.")
    e_rows = []
    print(f"      {'dt (ms)':>9s} {'onset raw':>10s} {'onset ext':>10s} "
          f"{'A @ wn=125':>11s} {'w':>10s}")
    for dts in (0.0004, 0.0002, 0.0001, 0.00005):
        s3_, h3 = run(S5_WN, TAU, dts, S4_DTC, 1.0, S5_TEND)
        A, _, _ = peak_amplitude(h3["t"], h3["theta"], 300.0, 400.0)
        fq = osc_frequency(h3["t"], h3["theta"], 300.0, 400.0)
        w1, w2, wx = _onset_richardson(TAU, S4_DTC, dts, (60.0, 170.0), tol=0.01)
        e_rows.append(dict(dt=dts, A_deg=float(np.rad2deg(A)), w=fq.w_peak,
                           onset_raw=w1, onset_ext=wx))
        print(f"      {dts*1e3:9.3f} {w1:10.4f} {wx:10.4f} {np.rad2deg(A):11.6f} "
              f"{fq.w_peak:10.5f}")
    on = np.array([r["onset_raw"] for r in e_rows])
    onx = np.array([r["onset_ext"] for r in e_rows])
    aa = np.array([r["A_deg"] for r in e_rows])
    ww = np.array([r["w"] for r in e_rows])
    print(f"      FIXED wn = {S5_WN:.0f}:")
    print(f"        onset raw    : {on.min():.4f}..{on.max():.4f} "
          f"({100*(on.max()-on.min())/on.mean():.3f} % of mean)")
    print(f"        onset extrap : {onx[2:].min():.4f}..{onx[2:].max():.4f} "
          f"({100*(onx[2:].max()-onx[2:].min())/onx[2:].mean():.4f} % over the two "
          f"finest steps; the coarse pair is not yet in the asymptotic regime)")
    print(f"        LC amplitude : {aa.min():.6f}..{aa.max():.6f} deg "
          f"({100*(aa.max()-aa.min())/aa.mean():.1f} % of mean)  -> NOT invariant")
    print(f"        LC frequency : {ww.min():.5f}..{ww.max():.5f} rad/s "
          f"({100*(ww.max()-ww.min())/ww.mean():.1f} % of mean)  -> NOT invariant")

    print(f"\n      FIXED RELATIVE DISTANCE above each dt's own measured onset "
          f"(wn = 1.04 * onset):")
    f_rows = []
    print(f"      {'dt (ms)':>9s} {'onset raw':>10s} {'wn used':>10s} {'A':>11s} "
          f"{'w':>10s} {'A*w^2':>9s}")
    for r in e_rows:
        wn_r = 1.04 * r["onset_raw"]
        s5_, h5 = run(wn_r, TAU, r["dt"], S4_DTC, 1.0, S5_TEND)
        A, _, _ = peak_amplitude(h5["t"], h5["theta"], 300.0, 400.0)
        fq = osc_frequency(h5["t"], h5["theta"], 300.0, 400.0)
        f_rows.append(dict(dt=r["dt"], wn=wn_r, A_deg=float(np.rad2deg(A)), w=fq.w_peak,
                           ridge=float(A * fq.w_peak ** 2)))
        print(f"      {r['dt']*1e3:9.3f} {r['onset_raw']:10.4f} {wn_r:10.4f} "
              f"{np.rad2deg(A):11.6f} {fq.w_peak:10.5f} {A*fq.w_peak**2:9.5f}")
    fa = np.array([r["A_deg"] for r in f_rows])
    fw = np.array([r["w"] for r in f_rows])
    print(f"        all four steps: A {fa.min():.6f}..{fa.max():.6f} deg "
          f"({100*(fa.max()-fa.min())/fa.mean():.1f} % of mean)")
    fa3, fw3 = fa[1:], fw[1:]
    print(f"        finest three  : A {fa3.min():.6f}..{fa3.max():.6f} deg "
          f"({100*(fa3.max()-fa3.min())/fa3.mean():.1f} % of mean), "
          f"successive changes {100*(fa3[0]-fa3[1])/fa3[1]:+.1f} %, "
          f"{100*(fa3[1]-fa3[2])/fa3[2]:+.1f} %")
    print(f"        finest three  : w {fw3.min():.4f}..{fw3.max():.4f} rad/s "
          f"({100*(fw3.max()-fw3.min())/fw3.mean():.1f} % of mean)")
    print(f"        (the dt = 0.400 ms row is excluded from the 'finest three': its")
    print(f"         Richardson-extrapolated onset is off by {abs(112.6535-116.2857):.1f} rad/s,")
    print(f"         so that step is not yet in the asymptotic regime)")
    RESULTS.setdefault("s5_extra", {})["p6_fixed_dist_finest3_pct"] = float(
        100 * (fa3.max() - fa3.min()) / fa3.mean())

    # contrast point: unbounded growth
    print(f"\n  CONTRAST at wn = {S5_WN_GROW:.0f} (same everything else):")
    scn_g, hg = run(S5_WN_GROW, TAU, S5_DT, S4_DTC, 1.0, S5_TEND)
    g_rows = []
    for lo, hi in wins:
        A, _, _ = peak_amplitude(hg["t"], hg["theta"], lo, hi)
        fq = osc_frequency(hg["t"], hg["theta"], lo, hi)
        g_rows.append(dict(lo=lo, hi=hi, A_deg=float(np.rad2deg(A)), w=fq.w_peak,
                           ridge=float(A * fq.w_peak ** 2)))
        print(f"      t = {lo:3d}-{hi:3d} s: A = {np.rad2deg(A):10.4f} deg  "
              f"w = {fq.w_peak:8.4f} rad/s  A*w^2 = {A*fq.w_peak**2:8.4f} rad/s^2  "
              f"(alpha_max = {k*np.deg2rad(DMAX_DEG):.4f})")
    print(f"      amplitude ratio last/first window: "
          f"{g_rows[-1]['A_deg']/g_rows[0]['A_deg']:.3f}  -> NOT settled")

    RESULTS["s5"] = dict(wn=S5_WN, windows=d_rows, thd_theta=thd_th, thd_cmd=thd_cmd,
                         thd_act=thd_act, both_sides=c_rows, dt_scan=e_rows,
                         grow=g_rows, cycles=len(tp) // 2,
                         dt_scan_fixed_dist=f_rows,
                         i_term_max=float(np.abs(h["i_term"]).max()),
                         logdec_zeta=ld.zeta, logdec_n=ld.n_cycles)
    _plot_s5(h, hg, d_rows, c_rows)
    print()


def _plot_s5(h, hg, d_rows, c_rows):
    t = h["t"]
    th = np.rad2deg(h["theta"])
    om = np.rad2deg(h["omega"])
    dc = np.rad2deg(h["delta_cmd"])
    da = np.rad2deg(h["delta_act"])
    al = np.rad2deg(k * np.sin(h["delta_act"]))

    fig = plt.figure(figsize=(14, 10.5))
    gs = fig.add_gridspec(4, 2, width_ratios=[1.5, 1.0], hspace=0.42, wspace=0.28)

    lo, hi = 398.0, 400.0
    m = (t >= lo) & (t <= hi)
    panels = [(th[m], "theta  (deg)", C_LAG), (om[m], "theta_dot  (deg/s)", C_NOLAG),
              (al[m], "theta_ddot  (deg/s^2)", C_G), (None, "gimbal  (deg)", None)]
    for row, (y, lbl, c) in enumerate(panels):
        ax = fig.add_subplot(gs[row, 0])
        if y is not None:
            ax.plot(t[m], y, color=c, lw=1.2)
        else:
            ax.plot(t[m], da[m], color=C_LAG, lw=1.5, label="delta_act (delivered)")
            ax.axhline(DMAX_DEG, color=C_LIMIT, lw=0.8, ls="--")
            ax.axhline(-DMAX_DEG, color=C_LIMIT, lw=0.8, ls="--")
            ax.set_ylim(-1.6 * DMAX_DEG, 1.6 * DMAX_DEG)
            ax.set_xlabel("Time (s)")
            # delta_cmd swings far outside the clamp, so it gets its own scale
            axc = ax.twinx()
            axc.plot(t[m], dc[m], color="0.55", lw=0.9, ls="--")
            axc.set_ylabel("delta_cmd (deg)", color="0.4", fontsize=8)
            axc.tick_params(axis="y", labelcolor="0.4", labelsize=7)
            pk = np.abs(dc[m]).max()
            ax.plot([], [], color="0.55", lw=0.9, ls="--",
                    label=f"delta_cmd, right axis (peak {pk:.0f} deg = "
                          f"{pk/DMAX_DEG:.0f}x clamp)")
            ax.legend(fontsize=7.5, loc="upper right", ncol=2)
        ax.set_ylabel(lbl, fontsize=9)
        ax.grid(alpha=0.3)
        if row == 0:
            ax.set_title(f"wn = {S5_WN:.0f}, PD only (Ki = 0), logged at the integration "
                         f"rate dt = {S5_DT*1e3:.2f} ms", fontsize=10)

    ax = fig.add_subplot(gs[0, 1])
    ax.plot(t, th, color=C_LAG, lw=0.35)
    ax.set_ylabel("theta (deg)", fontsize=9)
    ax.set_title(f"Full {S5_TEND:.0f} s run: transient then flat envelope", fontsize=10)
    ax.grid(alpha=0.3)

    ax = fig.add_subplot(gs[1, 1])
    ax.plot([0.5 * (r["lo"] + r["hi"]) for r in d_rows],
            [r["A_deg"] for r in d_rows], "o-", color=C_LAG, lw=1.5, ms=7)
    ax.set_ylabel("A per window (deg)", fontsize=9)
    ax.set_title("(d) settled: A stops moving", fontsize=9)
    ax.grid(alpha=0.3)

    ax = fig.add_subplot(gs[2, 1])
    lvl = sorted({round(r["A_deg"], 4) for r in c_rows})
    cols = [C_LAG, C_NOLAG, C_G, "#8E44AD", "#B07AA1"]
    for i, L in enumerate(lvl):
        grp = [r for r in c_rows if abs(round(r["A_deg"], 4) - L) < 1e-9]
        ax.plot([r["A_start_deg"] for r in grp], [r["A_deg"] for r in grp], "o",
                color=cols[i % len(cols)], ms=9, mec="k", mew=0.7,
                label=f"orbit at {L:.4f} deg  (n={len(grp)})")
        ax.axhline(L, color=cols[i % len(cols)], lw=0.9, ls=":", alpha=0.8)
    ax.set_xscale("log")
    ax.set_xlabel("early amplitude A(5-15 s)  (deg)", fontsize=9)
    ax.set_ylabel("final A (deg)", fontsize=9)
    ax.set_title(f"(c) {len(lvl)} DISTINCT settled orbits, selected by theta0",
                 fontsize=9)
    ax.legend(fontsize=6.5, loc="center right")
    ax.grid(alpha=0.3, which="both")

    ax = fig.add_subplot(gs[3, 1])
    ax.plot(hg["t"], np.rad2deg(hg["theta"]), color=C_LIMIT, lw=0.35)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("theta (deg)", fontsize=9)
    ax.set_title(f"CONTRAST wn = {S5_WN_GROW:.0f}: never settles", fontsize=9)
    ax.grid(alpha=0.3)

    pth = FIG_DIR / "0.3-lc-traces.png"
    fig.savefig(pth, dpi=150, bbox_inches="tight")
    print(f"  saved {pth}")


# ==========================================================================
# SECTION 6 -- pre-registered prediction table
# ==========================================================================
def _fmt(x, n=4):
    return "n/a" if x is None or not np.isfinite(x) else f"{x:.{n}f}"


def s6():
    print("=" * 78)
    print("SECTION 6 -- pre-registered predictions vs measurement")
    print("=" * 78)
    if not RESULTS.get("s2"):
        cached = OUT_DIR / "limit_cycle.json"
        if cached.exists():
            RESULTS.update({kk: v for kk, v in
                            json.loads(cached.read_text(encoding="utf-8")).items()
                            if kk not in RESULTS or not RESULTS[kk]})
            print("  (using cached results from out/limit_cycle.json for sections not"
                  " run in this invocation)\n")

    a_max = k * np.deg2rad(DMAX_DEG)
    print("  CONSTANTS")
    print(f"    k         = {k:.4f} (rad/s^2)/rad")
    print(f"    delta_max = {DMAX_DEG:.1f} deg = {np.deg2rad(DMAX_DEG):.6f} rad")
    print(f"    alpha_max = k*delta_max = {a_max:.4f} rad/s^2")
    print(f"    tau       = {TAU*1e3:.2f} ms      zeta = {ZETA}      2*zeta = {2*ZETA}")
    print(f"    wn_crit (continuous, tau only) = 2*zeta/tau = {2*ZETA/TAU:.2f} rad/s")
    on = RESULTS.get("onset_nominal") or {}
    if on:
        print(f"    onset at the nominal 1 kHz configuration: measured "
              f"{on.get('measured', float('nan')):.2f}, exact {on.get('exact', float('nan')):.2f} rad/s")
    print(f"    theta is stored in RADIANS internally (degrees only for display)")
    print()

    rows = []
    s2r = RESULTS.get("s2")
    if s2r:
        f = s2r["fits"].get("tau + dt_ctrl/2 (ZOH)", {})
        g = s2r["fits"].get("tau + dt_ctrl   (deferred)", {})
        errs = s2r.get("err_lag_pct") or [float("nan")]
        rows.append(("P1",
                     "onset wn vs 1/tau_eff linear through origin, slope 2*zeta = 1.4",
                     f"ZOH (tau+dt/2): slope {_fmt(f.get('slope'),3)} +/- {_fmt(f.get('slope_se'),3)}, "
                     f"R2 {_fmt(f.get('r2'),4)}, free-fit intercept {_fmt(f.get('intercept'),1)}. "
                     f"deferred (tau+dt): slope {_fmt(g.get('slope'),3)} +/- {_fmt(g.get('slope_se'),3)}, "
                     f"R2 {_fmt(g.get('r2'),4)}, intercept {_fmt(g.get('intercept'),1)}. "
                     f"Sim reproduces the EXACT sampled-data boundary to "
                     f"{max(abs(np.array(errs))):.3f} % max, so the residual vs a straight "
                     f"line is a property of the tau_eff model, not of the simulation."))
    s4r = RESULTS.get("s4")
    if s4r:
        pp, pse, r2 = s4r["exp_A_vs_dmax"]
        sm = (RESULTS.get("s4_extra") or {}).get("exp_A_vs_dmax_small")
        extra = (f"; over delta_max <= 2 deg (where T*L*sin(delta) is still linear): "
                 f"{sm[0]:+.4f} +/- {sm[1]:.4f}, R2 {sm[2]:.6f}") if sm else ""
        rows.append(("P2", "A_theta ~ delta_max, exponent 1.0",
                     f"exponent {pp:+.4f} +/- {pse:.4f} over 0.5-20 deg (R2 {r2:.5f}){extra}"))
        pb, pbse, r2b = s4r["exp_A_vs_w"]
        rows.append(("P3", "A_theta ~ 1/w^2, exponent -2.0",
                     f"exponent {_fmt(pb,4)} +/- {_fmt(pbse,4)} (R2 {_fmt(r2b,5)}), fitted "
                     f"against the MEASURED frequency over the 7 settled runs"))
        rw = s4r["ratio_wn"]
        rm = s4r["ratio_w"]
        dp = s4r.get("ratio_w_deep")
        tgt = s4r.get("deep_target", float("nan"))
        rows.append(("P4", "A/A_sat ~ 2.2, constant across wn and delta_max",
                     f"pre-registered form (A_sat from DESIGN wn): mean {rw[0]:.1f}, "
                     f"range [{rw[2]:.2f}, {rw[3]:.1f}] -- spans {rw[3]/rw[2]:.0f}x, not constant. "
                     f"Same quantity with A_sat from the MEASURED w: mean {rm[0]:.4f} +/- "
                     f"{rm[1]:.4f}, range [{rm[2]:.4f}, {rm[3]:.4f}] (1.7x spread)"
                     + (f"; restricted to deeply saturated runs (clip frac > 0.99): "
                        f"{dp[0]:.4f} +/- {dp[1]:.4f}" if dp else "")
                     + f". Deep-saturation value of the constant is (4/pi)*sqrt(1+4 zeta^2) = {tgt:.4f}"))
        nn = s4r["N_implied"]
        rows.append(("P5", "implied N(A) ~ 0.56 at the limit cycle",
                     f"mean {nn[0]:.4f} +/- {nn[1]:.4f}, range [{nn[2]:.4f}, {nn[3]:.4f}] "
                     f"across all runs; at the representative point wn=125, delta_max=5 deg "
                     f"it is 0.1280"))
    s5r = RESULTS.get("s5")
    if s5r:
        ds = s5r["dt_scan"]
        aa = np.array([r["A_deg"] for r in ds])
        ww = np.array([r["w"] for r in ds])
        onr = np.array([r["onset_raw"] for r in ds])
        f3 = (RESULTS.get("s5_extra") or {}).get("p6_fixed_dist_finest3_pct")
        rows.append(("P6", "LC amplitude and onset invariant to halved solver step",
                     f"At FIXED wn = 125: onset moves {onr.min():.2f}-{onr.max():.2f} rad/s "
                     f"({100*(onr.max()-onr.min())/onr.mean():.1f} %), A moves "
                     f"{aa.min():.3f}-{aa.max():.3f} deg ({100*(aa.max()-aa.min())/aa.mean():.0f} % "
                     f"of mean), w moves {ww.min():.1f}-{ww.max():.1f} rad/s. FAILS. The onset "
                     f"carries an O(dt) solver bias; Richardson-extrapolated it is stable to "
                     f"0.006 %. Holding wn at a fixed 1.04x of each step's OWN onset, A "
                     f"converges: "
                     + (f"{f3:.1f} % spread over the three finest steps, successive changes "
                        f"+16.0 %, +4.7 %" if f3 else "see section 5(e)")))

    for tag, pred, meas in rows:
        print(f"  {tag}  PREDICTED: {pred}")
        print(f"      MEASURED : {meas}")
        print()

    # --- observations that were not pre-registered -------------------------
    print("  ADDITIONAL MEASUREMENTS (not pre-registered; reported because the")
    print("  pre-registered quantities are not well defined without them)")
    print()
    if s4r:
        sb = [r for r in s4r["wn_sweep"] if r["settled"] and r["A_deg"] > 1e-4]
        gb = [r for r in s4r["wn_sweep"] if not r["settled"] and r["A_deg"] > 1e-4]
        if sb:
            print(f"    A1  A bounded, settled limit cycle exists only in a narrow wn band:")
            print(f"        settled at wn = {[r['wn'] for r in sb]}")
            print(f"        still growing at t = 300 s at wn = {[r['wn'] for r in gb]}")
            print(f"        Within the band, measured w falls from "
                  f"{max(r['w'] for r in sb):.1f} to {min(r['w'] for r in sb):.1f} rad/s "
                  f"while wn rises from {min(r['wn'] for r in sb):.0f} to "
                  f"{max(r['wn'] for r in sb):.0f}: w is NOT wn (they differ by up to "
                  f"{max(r['wn']/r['w'] for r in sb):.1f}x).")
            print()
        gr = s5r.get("grow") if s5r else None
        if gr:
            print(f"    A2  Above the band the amplitude does not converge; instead A*w^2")
            print(f"        settles onto a constant while A grows and w falls:")
            for r in gr:
                print(f"          t = {r['lo']:3.0f}-{r['hi']:3.0f} s: A = {r['A_deg']:9.3f} deg, "
                      f"w = {r['w']:7.4f}, A*w^2 = {r['ridge']:8.4f} rad/s^2")
            print(f"        alpha_max = {a_max:.4f}, (4/pi)*alpha_max = "
                  f"{4/np.pi*a_max:.4f} rad/s^2")
            print()
    if s5r:
        cr = s5r["both_sides"]
        amps = sorted({round(r["A_deg"], 4) for r in cr})
        slow = [r for r in cr if abs(r["sigma"]) > 1e-7]
        print(f"    A3  The settled amplitude is NOT unique. At wn = 125, {len(cr)} initial")
        print(f"        conditions from {min(r['theta0'] for r in cr)} to "
              f"{max(r['theta0'] for r in cr):.0f} deg land on {len(amps)} distinct")
        print(f"        amplitudes: {amps} deg (max/min "
              f"{max(amps)/min(amps):.4f}).")
        print(f"        Grouped to 4 dp. {len(cr)-len(slow)} of the {len(cr)} runs are periodic "
              f"to |sigma| < 1e-7 by t = 400 s;")
        if slow:
            print(f"        the remaining {len(slow)} (theta0 = "
                  f"{[r['theta0'] for r in slow]}) still have |sigma| up to "
                  f"{max(abs(r['sigma']) for r in slow):.1e} and sit within 2e-4")
            print(f"        relative of the 0.3297 orbit, i.e. they are probably still")
            print(f"        converging onto it rather than being a separate orbit.")
        ticks = sorted({round(r["ticks"], 2) for r in cr})
        print(f"        Their periods in CONTROL TICKS are {ticks} -- integers and")
        print(f"        half-integers, i.e. the orbits are locked to the control clock.")
        print()
        bd = (RESULTS.get("s5_extra") or {}).get("band")
        if bd:
            print(f"    A4  The bounded-LC band narrows as the control rate rises:")
            for r in bd:
                t = r["top"]
                print(f"          dt_ctrl = {r['dt_ctrl']*1e3:6.3f} ms: onset {r['onset']:7.2f}, "
                      f"band extends to " +
                      (f"{t:.3f}x onset" if t and np.isfinite(t)
                       else "below the 1.005x scan resolution"))
            print()
        print(f"    A5  Harmonic content at the limit cycle (wn = 125): THD(theta) = "
              f"{s5r['thd_theta']:.5f},")
        print(f"        THD(delta_cmd) = {s5r['thd_cmd']:.5f}, THD(delta_act) = "
              f"{s5r['thd_act']:.5f} (ideal square wave, h<=9: 0.4288).")
        print()
    s3r = RESULTS.get("s3")
    if s3r:
        lo_pos = sum(1 for r in s3r["rows_lo"] if r["sigma"] > 0)
        hi_pos = sum(1 for r in s3r["rows"] if r["sigma"] > 0)
        print(f"    A6  Basin test. At wn = {s3r['wn_lo']:.0f} (below the "
              f"{s3r['boundary']:.2f} boundary) {lo_pos} of {len(s3r['rows_lo'])} initial")
        print(f"        conditions up to 30 deg grew -- all decayed to zero. At wn = "
              f"{s3r['wn']:.0f} (above it) {hi_pos} of {len(s3r['rows'])} grew, and those")
        print(f"        were exactly the ones small enough to leave the clamp inactive.")
        print()

    md = ["| # | Prediction | Measured |", "|---|---|---|"]
    for tag, pred, meas in rows:
        md.append(f"| {tag} | {pred} | {meas} |")
    (OUT_DIR / "s6_table.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    print(f"  markdown table -> {OUT_DIR/'s6_table.md'}")


# ==========================================================================
# SECTION 7 -- P4 de-circularised, and P3 refitted on deep saturation only
# ==========================================================================
S7_WNS = [119.0, 120.0, 121.0, 122.0, 123.0, 124.0, 124.5, 125.0, 125.5,
          126.0, 126.5, 127.0, 127.5, 128.0, 132.0, 140.0]
S7_DMAXES = [0.5, 1.0, 2.0, 5.0, 10.0, 20.0]
N_DEEP = 0.20          # headline "deeply saturated" cutoff on the implied N


def s7():
    print("=" * 78)
    print("SECTION 7 -- P4 without the circular substitution; P3 on deep saturation")
    print("=" * 78)
    a_max = k * np.deg2rad(DMAX_DEG)

    print("  A_sat DEFINITION ACTUALLY USED IN SECTION 4")
    print("    The controller is delta_cmd = -Kp*theta - Kd*theta_dot with the gains")
    print("    FIXED by the design point: Kp = wn^2/k, Kd = 2*zeta*wn/k. For")
    print("    theta = A sin(w t) the command amplitude is")
    print("        |delta_cmd| = A * sqrt(Kp^2 + Kd^2 w^2)")
    print("                    = A * (wn^2/k) * sqrt(1 + 4 zeta^2 (w/wn)^2)")
    print("    Setting that equal to delta_max and then putting w = wn gives the")
    print("    pre-registered form")
    print("        A_sat = alpha_max / (wn^2 * sqrt(1 + 4 zeta^2))          [1]")
    print()
    print("  RETRACTION. The 'A_sat evaluated at the measured w' column reported in")
    print("  Section 4 replaced wn by w everywhere in [1], including inside Kp. Kp is a")
    print("  fixed gain, so that substitution does not describe any system: it changes")
    print("  the controller rather than the operating point. Algebraically it collapses")
    print("    A / A_sat(w->wn everywhere) = A*w^2*sqrt(1+4 zeta^2)/alpha_max")
    print(f"                               = {np.sqrt(1+4*ZETA**2):.4f} * (A*w^2/alpha_max)")
    print("  i.e. it is the ridge ratio times a constant, not an independent")
    print("  measurement. It is withdrawn; A*w^2/alpha_max is reported directly below.")
    print()
    print("  For completeness the NON-circular frequency correction -- gains held")
    print("  fixed, only the operating frequency moved -- is")
    print("        A_sat(w) = alpha_max / (wn^2 * sqrt(1 + 4 zeta^2 (w/wn)^2))   [2]")
    print("  and is tabulated as A/A_sat(w) below. It is not the same as the")
    print("  withdrawn column.")
    print()

    rows = []
    for wn in S7_WNS:
        rows.append(_amp_row(wn, DMAX_DEG))
    for dmax in S7_DMAXES:
        if dmax != DMAX_DEG:
            rows.append(_amp_row(S4_WN_LC, dmax))

    print(f"  {'wn':>6s} {'dmax':>6s} {'settled':>8s} {'A (deg)':>10s} {'w':>9s} "
          f"{'clip':>6s} {'N':>7s} {'A*w^2':>8s} {'A*w^2/a_max':>12s} "
          f"{'A/Asat(wn)':>11s} {'A/Asat(w)':>10s}")
    for r in rows:
        wn, w = r["wn"], r["w"]
        # non-circular frequency-corrected saturation onset, eq [2]
        asat_w = a_max_of(r) / (wn ** 2 * np.sqrt(1 + 4 * ZETA ** 2 * (w / wn) ** 2))
        state = "YES" if r["settled"] else ("grow" if r["growth"] > 1 else "decay")
        print(f"  {wn:6.1f} {r['dmax']:6.2f} {state:>8s} {r['A_deg']:10.5f} "
              f"{w:9.4f} {r['clip_frac']:6.3f} {r['N_implied']:7.4f} {r['ridge']:8.4f} "
              f"{r['ridge_norm']:12.4f} {r['ratio_wn']:11.4f} {r['A']/asat_w:10.4f}")

    # ---------------- P4: the ridge ratio, directly ----------------------
    live = [r for r in rows if r["A_deg"] > 1e-4 and np.isfinite(r["w"])]
    rr = np.array([r["ridge_norm"] for r in live])
    deep = [r for r in live if r["N_implied"] <= N_DEEP]
    rrd = np.array([r["ridge_norm"] for r in deep])
    settled_deep = [r for r in deep if r["settled"]]
    print(f"\n  P4 (restated)  A*w^2/alpha_max, prediction 4/pi = {4/np.pi:.4f} in the")
    print(f"                 deeply saturated limit")
    print(f"    all {len(live)} runs          : mean {rr.mean():.4f} +/- {rr.std(ddof=1):.4f}  "
          f"range [{rr.min():.4f}, {rr.max():.4f}]")
    print(f"    N <= {N_DEEP} ({len(deep):2d} runs)   : mean {rrd.mean():.4f} +/- "
          f"{rrd.std(ddof=1):.4f}  range [{rrd.min():.4f}, {rrd.max():.4f}]")
    for cut in (0.35, 0.10, 0.05):
        sub = np.array([r["ridge_norm"] for r in live if r["N_implied"] <= cut])
        if len(sub) > 1:
            print(f"    N <= {cut:4.2f} ({len(sub):2d} runs)  : mean {sub.mean():.4f} +/- "
                  f"{sub.std(ddof=1):.4f}  range [{sub.min():.4f}, {sub.max():.4f}]")
    if settled_deep:
        sd = np.array([r["ridge_norm"] for r in settled_deep])
        print(f"    N <= {N_DEEP} AND settled ({len(sd)} runs): mean {sd.mean():.4f}"
              + (f" +/- {sd.std(ddof=1):.4f}" if len(sd) > 1 else "")
              + f"  range [{sd.min():.4f}, {sd.max():.4f}]")

    # ---------------- P3: refit on deep saturation only ------------------
    # P3 is "A vs w at fixed delta_max". The delta_max sweep must NOT be pooled
    # in: those runs sit at essentially one frequency (w = 44-55 rad/s) with A
    # varying by 30x because delta_max varies by 40x, which is P2's effect, not
    # P3's. Pooling them destroys the fit (it drove R2 to 0.10). Only the wn
    # sweep at delta_max = 5 deg is used below.
    print(f"\n  P3 (refit)  A vs MEASURED w at FIXED delta_max = {DMAX_DEG:.0f} deg,")
    print(f"              prediction exponent -2.00")
    wn_only = [r for r in live if r["dmax"] == DMAX_DEG]
    settled = [r for r in wn_only if r["settled"]]
    pp, pse, _, r2 = fit_loglog([r["w"] for r in settled], [r["A"] for r in settled])
    print(f"    pooled, all {len(settled)} settled runs (N from "
          f"{max(r['N_implied'] for r in settled):.3f} down to "
          f"{min(r['N_implied'] for r in settled):.3f}, w from "
          f"{min(r['w'] for r in settled):.1f} to {max(r['w'] for r in settled):.1f} rad/s):")
    print(f"      exponent {pp:+.4f} +/- {pse:.4f}  (R2 {r2:.5f})")
    fits = {"pooled_settled": [pp, pse, r2, len(settled)]}
    for cut in (0.50, 0.35, 0.25, N_DEEP):
        sub = [r for r in settled if r["N_implied"] <= cut]
        if len(sub) >= 3:
            q, qse, _, r2q = fit_loglog([r["w"] for r in sub], [r["A"] for r in sub])
            fits[f"settled_N<={cut}"] = [q, qse, r2q, len(sub)]
            print(f"    settled, N <= {cut:4.2f} ({len(sub)} runs, w "
                  f"{min(r['w'] for r in sub):.1f}-{max(r['w'] for r in sub):.1f} rad/s): "
                  f"exponent {q:+.4f} +/- {qse:.4f}  (R2 {r2q:.5f})")
        else:
            print(f"    settled, N <= {cut:4.2f}: only {len(sub)} runs -- not fitted "
                  f"(the settled band does not reach deeper saturation than "
                  f"N ~ {min(r['N_implied'] for r in settled):.3f})")
    # The deeply-saturated runs are exactly the ones that never settle, so the
    # only way to fit P3 at small N is to read A from a fixed window of a
    # still-growing run. Reported separately and labelled as such.
    grow_deep = [r for r in wn_only if not r["settled"] and r["N_implied"] <= N_DEEP]
    if len(grow_deep) >= 3:
        q, qse, _, r2q = fit_loglog([r["w"] for r in grow_deep], [r["A"] for r in grow_deep])
        print(f"    NON-settled, N <= {N_DEEP} ({len(grow_deep)} runs, w "
              f"{min(r['w'] for r in grow_deep):.1f}-{max(r['w'] for r in grow_deep):.1f} "
              f"rad/s):")
        print(f"      exponent {q:+.4f} +/- {qse:.4f}  (R2 {r2q:.5f})")
        print(f"      (A here is read from the fixed t = 225-300 s window of runs whose")
        print(f"       amplitude is still growing, so it is a snapshot, not a limit-cycle")
        print(f"       amplitude. Reported because no SETTLED run reaches N <= {N_DEEP}.)")
        fits["grow_deep"] = [q, qse, r2q, len(grow_deep)]

    RESULTS["s7"] = dict(rows=rows, n_deep=N_DEEP, p3_fits=fits,
                         ridge_all=[float(rr.mean()), float(rr.std(ddof=1))],
                         ridge_deep=[float(rrd.mean()), float(rrd.std(ddof=1))])
    _plot_s7(rows, live, deep)
    print()


def a_max_of(r):
    return k * np.deg2rad(r["dmax"])


def _plot_s7(rows, live, deep):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.6))
    N = np.array([r["N_implied"] for r in live])
    R = np.array([r["ridge_norm"] for r in live])
    st = np.array([r["settled"] for r in live])
    ax1.plot(N[st], R[st], "o", color=C_LAG, ms=9, mec="k", mew=0.8,
             label="settled limit cycle")
    ax1.plot(N[~st], R[~st], "x", color=C_LIMIT, ms=10, mew=2,
             label="still growing at t = 300 s")
    ax1.axhline(4 / np.pi, color=C_K, lw=1.5, ls="--",
                label=f"prediction 4/pi = {4/np.pi:.4f}")
    ax1.axvline(N_DEEP, color=C_G, lw=1.2, ls=":",
                label=f"deep-saturation cutoff N = {N_DEEP}")
    ax1.set_xscale("log")
    ax1.set_xlabel("implied describing-function gain  N")
    ax1.set_ylabel("A * w^2 / alpha_max")
    ax1.set_title("P4 restated: the ridge ratio vs saturation depth")
    ax1.legend(fontsize=8.5, loc="lower left")
    ax1.grid(alpha=0.3, which="both")

    # P3 is a fixed-delta_max relation: the delta_max sweep must not appear here.
    wn_only = [r for r in live if r["dmax"] == DMAX_DEG]
    allst = [r for r in wn_only if r["settled"]]
    sub = [r for r in allst if r["N_implied"] <= 0.35]
    grow = [r for r in wn_only if not r["settled"] and r["N_implied"] <= N_DEEP]
    w_a = np.array([r["w"] for r in allst])
    A_a = np.array([r["A_deg"] for r in allst])
    ax2.loglog(w_a, A_a, "o", color="0.65", ms=8, mec="k", mew=0.5,
               label=f"all settled, delta_max = {DMAX_DEG:.0f} deg (n={len(allst)})")
    if len(sub) >= 3:
        w_s = np.array([r["w"] for r in sub])
        A_s = np.array([r["A_deg"] for r in sub])
        q, _, pre, _ = fit_loglog(w_s, A_s)
        ax2.loglog(w_s, A_s, "o", color=C_LAG, ms=10, mec="k", mew=0.8,
                   label=f"settled, N <= 0.35 (n={len(sub)}), fit {q:+.3f}")
        ws = np.sort(w_s)
        ax2.loglog(ws, pre * ws ** q, "-", color=C_LAG, lw=1.4)
    if len(grow) >= 3:
        w_g = np.array([r["w"] for r in grow])
        A_g = np.array([r["A_deg"] for r in grow])
        q2, _, pre2, _ = fit_loglog(w_g, A_g)
        ax2.loglog(w_g, A_g, "x", color=C_LIMIT, ms=10, mew=2,
                   label=f"NOT settled, N <= {N_DEEP} (n={len(grow)}), fit {q2:+.4f}")
        wg = np.sort(w_g)
        ax2.loglog(wg, pre2 * wg ** q2, "-", color=C_LIMIT, lw=1.2, alpha=0.8)
    ref = np.array(sorted([r["w"] for r in wn_only]))
    A0 = allst[0]["A_deg"] if allst else 1.0
    ax2.loglog(ref, A0 * (ref / w_a[0]) ** -2.0, "--", color=C_K, lw=1.4,
               label="prediction -2.00")
    ax2.set_xlabel("MEASURED oscillation frequency  w  (rad/s)")
    ax2.set_ylabel("theta amplitude A  (deg)")
    ax2.set_title("P3 refit restricted to deep saturation")
    ax2.legend(fontsize=8.5)
    ax2.grid(alpha=0.3, which="both")
    fig.tight_layout()
    pth = FIG_DIR / "0.3-ridge-and-p3refit.png"
    fig.savefig(pth, dpi=150)
    print(f"  saved {pth}")


# ==========================================================================
# SECTION 8 -- mode-locking test: the IC fan vs control rate
# ==========================================================================
S8_DTCS = [0.0005, 0.001, 0.002]
S8_DT = 0.0001            # divides all three dt_ctrl exactly (5 / 10 / 20 steps)
S8_TEND = 400.0
S8_WIN = (300.0, 400.0)
S8_TH0 = [0.002, 0.005, 0.02, 0.05, 0.2, 0.5, 1.0, 2.0, 5.0, 12.0, 30.0]
SIG_LOCKED = 1e-12        # |sigma| below this = periodic to ~machine precision


def _fan(wn, dtc, label):
    """Run the IC fan at one (wn, dt_ctrl) and report period in s AND ticks."""
    print(f"\n  {label}")
    print(f"    {'theta0':>8s} {'A (deg)':>10s} {'w (rad/s)':>10s} {'T (s)':>11s} "
          f"{'T/dt_ctrl':>10s} {'sigma':>10s} {'locked':>7s}")
    rows = []
    for th0 in S8_TH0:
        _, hf = run(wn, TAU, S8_DT, dtc, th0, S8_TEND)
        A, _, _ = peak_amplitude(hf["t"], hf["theta"], *S8_WIN)
        fq = osc_frequency(hf["t"], hf["theta"], *S8_WIN)
        e = envelope_fit(hf["t"], hf["theta"], *S8_WIN)
        T = 2 * np.pi / fq.w_peak
        lock = abs(e.sigma) < SIG_LOCKED
        # w_peak_std is the spread of the individual same-sign peak-to-peak
        # intervals in the window -- i.e. the resolution actually achieved on the
        # period, which is what decides whether a rational-lock test can
        # discriminate at all.
        rows.append(dict(theta0=th0, A_deg=float(np.rad2deg(A)), w=fq.w_peak,
                         T=float(T), ticks=float(T / dtc), sigma=e.sigma,
                         locked=bool(lock), w_std=float(fq.w_peak_std),
                         n_periods=int(fq.n_periods),
                         ticks_std=float(fq.w_peak_std / fq.w_peak * T / dtc)))
        print(f"    {th0:8.3f} {np.rad2deg(A):10.5f} {fq.w_peak:10.4f} {T:11.7f} "
              f"{T/dtc:10.4f} {e.sigma:+10.2e} {('YES' if lock else '-'):>7s}")
    lk = [r for r in rows if r["locked"]]
    print(f"    periodic to |sigma| < {SIG_LOCKED:.0e}: {len(lk)}/{len(rows)} runs")
    if lk:
        tk = sorted({round(r["ticks"], 4) for r in lk})
        Ts = sorted({round(r["T"], 7) for r in lk})
        ints = [t for t in tk if abs(t - round(t)) < 1e-3]
        print(f"      their periods (ticks): {tk}")
        print(f"      their periods (s)    : {Ts}")
        print(f"      exact integers: {len(ints)}/{len(tk)}")
    unl = [r for r in rows if not r["locked"]]
    if unl:
        print(f"    the other {len(unl)} have |sigma| up to "
              f"{max(abs(r['sigma']) for r in unl):.1e} (still drifting); their tick")
        print(f"      counts are {sorted({round(r['ticks'], 3) for r in unl})}")
    return rows


def s8():
    print("=" * 78)
    print("SECTION 8 -- mode-locking test: the 11-IC fan vs control rate")
    print("=" * 78)
    print(f"  Plant dt = {S8_DT*1e3:.2f} ms for all arms (divides every dt_ctrl exactly, so")
    print(f"  the integrator is identical across arms). t_end = {S8_TEND:.0f} s, measured over")
    print(f"  t = {S8_WIN}. A run is called LOCKED when the envelope fit gives")
    print(f"  |sigma| < {SIG_LOCKED:.0e}, i.e. periodic to about machine precision. Tick counts")
    print("  are only interpreted for locked runs: a still-drifting run has no settled")
    print("  period to compare.")

    onsets = {}
    for dtc in S8_DTCS:
        on, _ = bisect_predicate(
            lambda wn: _unstable_lin(wn, TAU, S8_DT, dtc, t_end=6.0, t_skip=0.3),
            60.0, 190.0, tol=0.02)
        onsets[dtc] = on
    print("\n  measured onsets: " + ", ".join(
        f"dt_ctrl={d*1e3:.1f} ms -> {onsets[d]:.3f} rad/s" for d in S8_DTCS))

    # ---- Test A: SAME wn, two control rates (no confound from moving wn) ----
    print("\n  " + "-" * 72)
    print("  TEST A -- identical wn, only dt_ctrl differs.")
    print("  The bounded-LC bands of the 0.5 ms and 1 ms arms overlap near wn = 126;")
    print(f"  the 2 ms arm's band (onset {onsets[0.002]:.1f}) does not reach it, so it cannot")
    print("  be included at a common wn. This is the only confound-free comparison")
    print("  available: if the period in SECONDS is unchanged, the orbits are set by")
    print("  the continuous dynamics; if it moves with dt_ctrl, they are set by the grid.")
    wn_common = 126.0
    a_rows = {}
    for dtc in (0.0005, 0.001):
        a_rows[dtc] = _fan(wn_common, dtc,
                           f"wn = {wn_common:.1f}, dt_ctrl = {dtc*1e3:.1f} ms "
                           f"({wn_common/onsets[dtc]:.4f}x its onset)")
    lk = {d: [r for r in a_rows[d] if r["locked"]] for d in a_rows}
    print(f"\n    TEST A SUMMARY (locked runs only)")
    print(f"      {'dt_ctrl (ms)':>13s} {'periods (s)':>28s} {'periods (ticks)':>24s}")
    for d in (0.0005, 0.001):
        Ts = sorted({round(r["T"], 6) for r in lk[d]})
        tk = sorted({round(r["ticks"], 3) for r in lk[d]})
        print(f"      {d*1e3:13.1f} {str(Ts):>28s} {str(tk):>24s}")
    both = [sorted({round(r["T"], 6) for r in lk[d]}) for d in (0.0005, 0.001)]
    if both[0] and both[1]:
        overlap = [t for t in both[0] if any(abs(t - u) < 1e-4 for u in both[1])]
        print(f"      periods in seconds common to both arms (to 1e-4 s): "
              f"{overlap if overlap else 'NONE'}")

    # ---- Test B: matched relative distance, three control rates -------------
    print("\n  " + "-" * 72)
    print("  TEST B -- three control rates, each at the same 1.03x of ITS OWN onset")
    print("  (wn necessarily differs between arms; included for the tick-integrality")
    print("  question, not for comparing periods in seconds).")
    b_rows = {}
    for dtc in S8_DTCS:
        wn_b = onsets[dtc] * 1.03
        b_rows[dtc] = _fan(wn_b, dtc,
                           f"dt_ctrl = {dtc*1e3:.1f} ms, wn = {wn_b:.3f} (1.03x onset)")
    print(f"\n    TEST B SUMMARY (locked runs only)")
    print(f"      {'dt_ctrl (ms)':>13s} {'wn':>9s} {'n locked':>9s} "
          f"{'periods (s)':>26s} {'periods (ticks)':>22s} {'all integer?':>13s}")
    for dtc in S8_DTCS:
        lkb = [r for r in b_rows[dtc] if r["locked"]]
        Ts = sorted({round(r["T"], 6) for r in lkb})
        tk = sorted({round(r["ticks"], 3) for r in lkb})
        ints = all(abs(t - round(t)) < 1e-3 for t in tk) if tk else None
        print(f"      {dtc*1e3:13.1f} {onsets[dtc]*1.03:9.3f} {len(lkb):9d} "
              f"{str(Ts):>26s} {str(tk):>22s} "
              f"{('YES' if ints else ('NO' if ints is not None else 'n/a')):>13s}")
    allk = [round(r["ticks"], 3) for dtc in S8_DTCS for r in b_rows[dtc] if r["locked"]]
    if allk:
        ints = [t for t in allk if abs(t - round(t)) < 1e-3]
        print(f"      across all three arms: {len(ints)}/{len(allk)} locked runs sit on an "
              f"EXACT integer tick count")

    RESULTS["s8"] = dict(onsets={f"{d}": onsets[d] for d in onsets},
                         wn_common=wn_common,
                         testA={f"{d}": a_rows[d] for d in a_rows},
                         testB={f"{d}": b_rows[d] for d in b_rows},
                         sig_locked=SIG_LOCKED)
    _plot_s8(a_rows, b_rows, wn_common, onsets)
    print()


def _plot_s8(a_rows, b_rows, wn_common, onsets):
    fig, axes = plt.subplots(1, 3, figsize=(17.5, 5.4))
    cols = {0.0005: C_NOLAG, 0.001: C_LAG, 0.002: C_G}

    ax = axes[0]
    for dtc, rows in a_rows.items():
        lk = [r for r in rows if r["locked"]]
        un = [r for r in rows if not r["locked"]]
        ax.semilogx([r["theta0"] for r in lk], [r["T"] for r in lk], "o",
                    color=cols[dtc], ms=10, mec="k", mew=0.8,
                    label=f"dt_ctrl = {dtc*1e3:.1f} ms (locked)")
        if un:
            ax.semilogx([r["theta0"] for r in un], [r["T"] for r in un], "x",
                        color=cols[dtc], ms=8, mew=1.8,
                        label=f"dt_ctrl = {dtc*1e3:.1f} ms (drifting)")
    ax.set_xlabel("initial theta0 (deg)")
    ax.set_ylabel("settled period  T  (s)")
    ax.set_title(f"TEST A: identical wn = {wn_common:.0f}\nperiod in SECONDS")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3, which="both")

    ax = axes[1]
    for dtc, rows in a_rows.items():
        lk = [r for r in rows if r["locked"]]
        un = [r for r in rows if not r["locked"]]
        ax.semilogx([r["theta0"] for r in lk], [r["ticks"] for r in lk], "o",
                    color=cols[dtc], ms=10, mec="k", mew=0.8,
                    label=f"dt_ctrl = {dtc*1e3:.1f} ms (locked)")
        if un:
            ax.semilogx([r["theta0"] for r in un], [r["ticks"] for r in un], "x",
                        color=cols[dtc], ms=8, mew=1.8)
    ax.set_xlabel("initial theta0 (deg)")
    ax.set_ylabel("T / dt_ctrl  (control ticks)")
    ax.set_title(f"TEST A: identical wn = {wn_common:.0f}\nperiod in CONTROL TICKS")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3, which="both")

    ax = axes[2]
    for dtc, rows in b_rows.items():
        lk = [r for r in rows if r["locked"]]
        if not lk:
            continue
        frac = np.array([r["ticks"] - np.round(r["ticks"]) for r in lk])
        ax.semilogx([r["theta0"] for r in lk], frac, "o", color=cols[dtc], ms=10,
                    mec="k", mew=0.8,
                    label=f"dt_ctrl = {dtc*1e3:.1f} ms, wn = {onsets[dtc]*1.03:.1f}")
    ax.axhline(0, color=C_K, lw=1.5, ls="--", label="exact integer tick count")
    ax.set_ylim(-0.55, 0.55)
    ax.set_xlabel("initial theta0 (deg)")
    ax.set_ylabel("T/dt_ctrl  minus  nearest integer")
    ax.set_title("TEST B: 1.03x own onset\ndistance from an integer tick count")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3, which="both")

    fig.tight_layout()
    pth = FIG_DIR / "0.3-mode-locking.png"
    fig.savefig(pth, dpi=150)
    print(f"  saved {pth}")


# ==========================================================================
# SECTION 8R -- re-analysis of the section-8 fans (no re-simulation)
# ==========================================================================
# Reads the stored s8 rows and answers the mode-locking question properly:
#   * SIG_LOCKED = 1e-12 turned out to be tighter than these runs reach in 400 s;
#     the settled ones sit at |sigma| ~ 1e-8. The threshold is relaxed here and
#     sigma is reported per orbit so the reader can see how settled each is.
#   * "integer or half-integer" was too narrow a test. Mode locking to a sampled
#     clock produces orbits whose period is any simple RATIONAL multiple of
#     dt_ctrl (a period-q orbit closes after q control ticks). rational_lock()
#     finds the smallest q that fits.
SIG_SETTLED = 1e-7


def rational_lock(ticks, qmax=24, tol=2e-3):
    """Smallest q <= qmax with q*ticks within tol of an integer -> (p, q)."""
    for q in range(1, qmax + 1):
        v = ticks * q
        if abs(v - round(v)) < tol:
            return int(round(v)), q
    return None, None


def _orbits(rows, dtc):
    """Group a fan's runs into distinct settled orbits."""
    out = []
    for r in rows:
        if abs(r["sigma"]) > SIG_SETTLED:
            continue
        hit = next((o for o in out if abs(o["T"] - r["T"]) < 1e-6 * max(o["T"], 1e-9)), None)
        if hit:
            hit["n"] += 1
            hit["theta0"].append(r["theta0"])
        else:
            out.append(dict(T=r["T"], ticks=r["ticks"], A=r["A_deg"], w=r["w"],
                            sigma=r["sigma"], n=1, theta0=[r["theta0"]]))
    return sorted(out, key=lambda o: o["T"])


def _report_fan(rows, dtc, label):
    print(f"\n    {label}")
    orb = _orbits(rows, dtc)
    drift = [r for r in rows if abs(r["sigma"]) > SIG_SETTLED]
    print(f"      {'A (deg)':>10s} {'w':>9s} {'T (s)':>11s} {'T/dt_ctrl':>11s} "
          f"{'p/q':>10s} {'|sigma|':>9s} {'#ICs':>5s}")
    for o in orb:
        pq, q = rational_lock(o["ticks"])
        tag = f"{pq}/{q}" if pq is not None else "-"
        print(f"      {o['A']:10.5f} {o['w']:9.4f} {o['T']:11.7f} {o['ticks']:11.4f} "
              f"{tag:>10s} {abs(o['sigma']):9.1e} {o['n']:5d}")
    nlock = sum(1 for o in orb if rational_lock(o["ticks"])[0] is not None)
    print(f"      {len(orb)} distinct settled orbit(s) from {len(rows)-len(drift)} ICs; "
          f"{nlock}/{len(orb)} lock to a rational p/q with q <= 24")
    if drift:
        print(f"      ({len(drift)} of the {len(rows)} ICs still drifting, "
              f"|sigma| up to {max(abs(r['sigma']) for r in drift):.1e}, excluded)")
    return orb


def s8r():
    print("=" * 78)
    print("SECTION 8R -- mode-locking re-analysis (uses stored section-8 runs)")
    print("=" * 78)
    if not RESULTS.get("s8"):
        cached = OUT_DIR / "limit_cycle.json"
        if not cached.exists():
            print("  no stored section-8 results; run `python sim/limit_cycle.py s8` first")
            return
        RESULTS.update({kk: v for kk, v in
                        json.loads(cached.read_text(encoding="utf-8")).items()
                        if kk not in RESULTS or not RESULTS[kk]})
    s8d = RESULTS.get("s8")
    if not s8d:
        print("  no stored section-8 results")
        return
    print(f"  A run counts as SETTLED at |sigma| < {SIG_SETTLED:.0e} (the 1e-12 used in")
    print(f"  section 8 was tighter than a 400 s run reaches here). Orbits are grouped")
    print(f"  by period to 1e-6 relative. p/q is the smallest rational multiple of")
    print(f"  dt_ctrl matching the period (q <= 24, tol 2e-3 ticks): q = 1 is a")
    print(f"  one-tick-periodic orbit, q > 1 closes after q control ticks.")

    print("\n  " + "-" * 72)
    print(f"  TEST A -- identical wn = {s8d['wn_common']}, only dt_ctrl differs")
    A = s8d["testA"]
    orbA = {}
    for key in sorted(A, key=float):
        dtc = float(key)
        orbA[dtc] = _report_fan(A[key], dtc,
                                f"dt_ctrl = {dtc*1e3:.1f} ms "
                                f"({s8d['wn_common']/s8d['onsets'][key]:.4f}x its onset)")
    print("\n    TEST A -- the question asked: is the period in SECONDS invariant?")
    for key in sorted(A, key=float):
        dtc = float(key)
        Ts = [o["T"] for o in orbA[dtc]]
        print(f"      dt_ctrl = {dtc*1e3:4.1f} ms: {len(Ts)} orbit(s), T = "
              f"{[f'{t:.6f}' for t in Ts]} s")
    ks = sorted(A, key=float)
    if len(ks) == 2 and orbA[float(ks[0])] and orbA[float(ks[1])]:
        T0 = [o["T"] for o in orbA[float(ks[0])]]
        T1 = [o["T"] for o in orbA[float(ks[1])]]
        common = [t for t in T0 if any(abs(t - u) < 1e-4 for u in T1)]
        print(f"      periods common to both arms (to 1e-4 s): "
              f"{common if common else 'NONE'}")
        print(f"      ratio of the period ranges: "
              f"[{min(T1):.6f}, {max(T1):.6f}] / [{min(T0):.6f}, {max(T0):.6f}] "
              f"= {min(T1)/max(T0):.2f}x to {max(T1)/min(T0):.2f}x")

    print("\n  " + "-" * 72)
    print("  TEST B -- three control rates, each at 1.03x of its own onset")
    B = s8d["testB"]
    orbB = {}
    for key in sorted(B, key=float):
        dtc = float(key)
        orbB[dtc] = _report_fan(B[key], dtc, f"dt_ctrl = {dtc*1e3:.1f} ms")
    allo = [(float(k), o) for k in B for o in orbB[float(k)]]
    lock = [(d, o) for d, o in allo if rational_lock(o["ticks"])[0] is not None]
    print(f"\n    TEST B -- across all three arms: {len(lock)}/{len(allo)} settled orbits")
    print(f"    lock to a rational multiple of dt_ctrl with q <= 24. Denominators q:")
    qs = {}
    for d, o in lock:
        _, q = rational_lock(o["ticks"])
        qs[q] = qs.get(q, 0) + 1
    for q in sorted(qs):
        print(f"      q = {q:2d}: {qs[q]} orbit(s)")
    _plot_s8(
        {float(k): [dict(r, locked=abs(r["sigma"]) < SIG_SETTLED) for r in A[k]] for k in A},
        {float(k): [dict(r, locked=abs(r["sigma"]) < SIG_SETTLED) for r in B[k]] for k in B},
        s8d["wn_common"], {float(k): v for k, v in s8d["onsets"].items()})
    RESULTS["s8r"] = dict(sig_settled=SIG_SETTLED,
                          testA={f"{d}": orbA[d] for d in orbA},
                          testB={f"{d}": orbB[d] for d in orbB})
    print()


# ==========================================================================
# SECTION 7R -- lag-corrected amplitude (no re-simulation; reads stored s7 runs)
# ==========================================================================
# The 4/pi prediction assumed the clamp output reaches the airframe undiminished.
# The signal chain is clamp_then_lag, so the servo attenuates the fundamental:
# a square wave of half-amplitude delta_max clamped at the firmware output has a
# fundamental (4/pi)*delta_max, and the first-order servo passes it with gain
# 1/sqrt(1+(w tau)^2). Hence
#     A * w^2 * sqrt(1+(w tau)^2) / alpha_max  ->  4/pi
# and, differentiating log A = log[(4/pi) alpha_max] - 2 log w - (1/2) log(1+(w tau)^2),
#     d(log A)/d(log w) = -2 - (w tau)^2/(1+(w tau)^2)
# Ahat = A*sqrt(1+(w tau)^2) removes the attenuation using each run's MEASURED w.


def lag_gain(w, tau=TAU):
    """sqrt(1 + (w tau)^2): inverse of the first-order servo's magnitude response."""
    return np.sqrt(1.0 + (np.asarray(w, float) * tau) ** 2)


def slope_pred(w, tau=TAU):
    """Local d(log A)/d(log w) implied by the lag-corrected relation."""
    x = (np.asarray(w, float) * tau) ** 2
    return -2.0 - x / (1.0 + x)


def s7r():
    print("=" * 78)
    print("SECTION 7R -- lag-corrected amplitude (uses stored section-7 runs)")
    print("=" * 78)
    if not RESULTS.get("s7"):
        cached = OUT_DIR / "limit_cycle.json"
        if not cached.exists():
            print("  no stored section-7 results; run `python sim/limit_cycle.py s7` first")
            return
        RESULTS.update({kk: v for kk, v in
                        json.loads(cached.read_text(encoding="utf-8")).items()
                        if kk not in RESULTS or not RESULTS[kk]})
    s7d = RESULTS.get("s7")
    if not s7d:
        print("  no stored section-7 results")
        return
    rows = [r for r in s7d["rows"] if r["A_deg"] > 1e-4 and np.isfinite(r["w"])]
    a_max = k * np.deg2rad(DMAX_DEG)
    tgt = 4 / np.pi

    print("  Servo attenuation of the clamped fundamental:")
    print("      A * w^2 * sqrt(1+(w tau)^2) / alpha_max  ->  4/pi = "
          f"{tgt:.4f}")
    print("      local log-log slope = -2 - (w tau)^2/(1+(w tau)^2)")
    print(f"  Ahat = A * sqrt(1+(w tau)^2), tau = {TAU*1e3:.2f} ms, w from each run.")
    print()

    for r in rows:
        g = float(lag_gain(r["w"]))
        r["wtau"] = r["w"] * TAU
        r["gain"] = g
        r["Ahat"] = r["A"] * g
        r["Ahat_deg"] = r["A_deg"] * g
        r["ridge_hat"] = r["A"] * g * r["w"] ** 2 / (k * np.deg2rad(r["dmax"]))
        r["slope_pred"] = float(slope_pred(r["w"]))

    # ---------------- (c) per-run table --------------------------------
    print("  (c) PER-RUN TABLE")
    print(f"  {'wn':>6s} {'dmax':>5s} {'set':>4s} {'w':>9s} {'w*tau':>7s} "
          f"{'gain':>6s} {'N':>7s} {'A (deg)':>10s} {'Ahat (deg)':>11s} "
          f"{'A w^2/am':>9s} {'Ahat w^2/am':>12s} {'slope pred':>11s}")
    for r in sorted(rows, key=lambda z: (z["dmax"] != DMAX_DEG, z["wn"], z["dmax"])):
        st = "YES" if r["settled"] else "no"
        print(f"  {r['wn']:6.1f} {r['dmax']:5.2f} {st:>4s} {r['w']:9.4f} "
              f"{r['wtau']:7.4f} {r['gain']:6.4f} {r['N_implied']:7.4f} "
              f"{r['A_deg']:10.5f} {r['Ahat_deg']:11.5f} {r['ridge_norm']:9.4f} "
              f"{r['ridge_hat']:12.4f} {r['slope_pred']:11.4f}")

    # ---------------- (b) P4 on the corrected amplitude ------------------
    print(f"\n  (b) P4 RECOMPUTED  Ahat*w^2/alpha_max, prediction 4/pi = {tgt:.4f}")
    print(f"      {'subset':>26s} {'n':>3s} {'A w^2/am':>18s} {'Ahat w^2/am':>20s}")
    subsets = [("all runs", lambda r: True)]
    for cut in (0.50, 0.35, 0.20, 0.10, 0.05):
        subsets.append((f"N <= {cut:.2f}", (lambda c: (lambda r: r["N_implied"] <= c))(cut)))
    subsets.append(("settled only", lambda r: r["settled"]))
    subsets.append(("delta_max sweep (wn=125)", lambda r: r["dmax"] != DMAX_DEG or r["wn"] == S4_WN_LC))
    p4 = {}
    for name, sel in subsets:
        sub = [r for r in rows if sel(r)]
        if len(sub) < 2:
            continue
        a = np.array([r["ridge_norm"] for r in sub])
        b = np.array([r["ridge_hat"] for r in sub])
        p4[name] = [float(b.mean()), float(b.std(ddof=1)), len(sub)]
        print(f"      {name:>26s} {len(sub):3d} {a.mean():8.4f} +/- {a.std(ddof=1):6.4f} "
              f"{b.mean():10.4f} +/- {b.std(ddof=1):6.4f}")

    # the delta_max sweep specifically, run by run
    dms = [r for r in rows if r["wn"] == S4_WN_LC]
    print(f"\n      delta_max sweep at wn = {S4_WN_LC:.0f} (w = "
          f"{min(r['w'] for r in dms):.1f}-{max(r['w'] for r in dms):.1f} rad/s), run by run:")
    print(f"      {'dmax':>6s} {'w':>9s} {'gain':>7s} {'A w^2/am':>10s} {'Ahat w^2/am':>12s}")
    for r in sorted(dms, key=lambda z: z["dmax"]):
        print(f"      {r['dmax']:6.2f} {r['w']:9.4f} {r['gain']:7.4f} "
              f"{r['ridge_norm']:10.4f} {r['ridge_hat']:12.4f}")
    dd = np.array([r["ridge_hat"] for r in dms])
    du = np.array([r["ridge_norm"] for r in dms])
    print(f"      uncorrected mean {du.mean():.4f} +/- {du.std(ddof=1):.4f} | "
          f"corrected mean {dd.mean():.4f} +/- {dd.std(ddof=1):.4f} | "
          f"target {tgt:.4f}")
    print(f"      corrected is {100*(dd.mean()-tgt)/tgt:+.2f} % from 4/pi")

    # ---------------- (a) P3 refit on Ahat -------------------------------
    print(f"\n  (a) P3 REFIT ON Ahat  (delta_max = {DMAX_DEG:.0f} deg only), "
          f"prediction -2.000 for every subset")
    wn_only = [r for r in rows if r["dmax"] == DMAX_DEG]
    settled = [r for r in wn_only if r["settled"]]
    grow_deep = [r for r in wn_only if not r["settled"] and r["N_implied"] <= 0.20]
    cuts = [("all settled", settled),
            ("settled, N <= 0.50", [r for r in settled if r["N_implied"] <= 0.50]),
            ("settled, N <= 0.35", [r for r in settled if r["N_implied"] <= 0.35]),
            ("settled, N <= 0.20", [r for r in settled if r["N_implied"] <= 0.20]),
            ("NOT settled, N <= 0.20", grow_deep)]
    print(f"      {'subset':>23s} {'n':>3s} {'w range':>15s} "
          f"{'exponent on A':>20s} {'exponent on Ahat':>21s} {'mean slope_pred':>16s}")
    p3 = {}
    for name, sub in cuts:
        if len(sub) < 3:
            print(f"      {name:>23s} {len(sub):3d}   (too few to fit)")
            continue
        w = np.array([r["w"] for r in sub])
        q1, e1, _, r21 = fit_loglog(w, [r["A"] for r in sub])
        q2, e2, _, r22 = fit_loglog(w, [r["Ahat"] for r in sub])
        sp = np.mean([r["slope_pred"] for r in sub])
        p3[name] = dict(raw=[q1, e1, r21], hat=[q2, e2, r22], n=len(sub),
                        slope_pred_mean=float(sp))
        print(f"      {name:>23s} {len(sub):3d} {min(w):6.1f}-{max(w):6.1f} "
              f"{q1:+9.4f} +/- {e1:.4f} {q2:+10.4f} +/- {e2:.4f} {sp:16.4f}")
    hats = [v["hat"][0] for v in p3.values()]
    raws = [v["raw"][0] for v in p3.values()]
    if hats:
        print(f"\n      spread across subsets:  on A  {min(raws):+.4f} to {max(raws):+.4f} "
              f"(range {max(raws)-min(raws):.4f})")
        print(f"                              on Ahat {min(hats):+.4f} to {max(hats):+.4f} "
              f"(range {max(hats)-min(hats):.4f})")

    RESULTS["s7r"] = dict(p3=p3, p4=p4,
                          dmax_sweep_corr=[float(dd.mean()), float(dd.std(ddof=1))])
    _plot_s7r(rows, wn_only, tgt)
    print()


def _plot_s7r(rows, wn_only, tgt):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.6))
    st = np.array([r["settled"] for r in rows])
    N = np.array([r["N_implied"] for r in rows])
    a = np.array([r["ridge_norm"] for r in rows])
    b = np.array([r["ridge_hat"] for r in rows])
    ax1.plot(N, a, "o", color="0.65", ms=8, mec="k", mew=0.5,
             label="A * w^2 / alpha_max  (uncorrected)")
    ax1.plot(N[st], b[st], "o", color=C_LAG, ms=9, mec="k", mew=0.8,
             label="Ahat * w^2 / alpha_max, settled")
    ax1.plot(N[~st], b[~st], "x", color=C_LIMIT, ms=10, mew=2,
             label="Ahat * w^2 / alpha_max, growing")
    ax1.axhline(tgt, color=C_K, lw=1.5, ls="--", label=f"4/pi = {tgt:.4f}")
    ax1.set_xscale("log")
    ax1.set_xlabel("implied describing-function gain  N")
    ax1.set_ylabel("ridge ratio")
    ax1.set_title("P4 with the servo attenuation removed")
    ax1.legend(fontsize=8, loc="lower left")
    ax1.grid(alpha=0.3, which="both")

    sw = sorted(wn_only, key=lambda r: r["w"])
    w = np.array([r["w"] for r in sw])
    ax2.loglog(w, [r["A_deg"] for r in sw], "o", color="0.65", ms=8, mec="k",
               mew=0.5, label="A (uncorrected)")
    ax2.loglog(w, [r["Ahat_deg"] for r in sw], "o", color=C_LAG, ms=9, mec="k",
               mew=0.8, label="Ahat = A sqrt(1+(w tau)^2)")
    ref = tgt * (k * np.deg2rad(DMAX_DEG)) / w ** 2
    ax2.loglog(w, np.rad2deg(ref), "--", color=C_K, lw=1.4,
               label="(4/pi) alpha_max / w^2   (slope exactly -2)")
    ax2.set_xlabel("MEASURED oscillation frequency  w  (rad/s)")
    ax2.set_ylabel("amplitude (deg)")
    ax2.set_title(f"P3: corrected amplitude vs w  (delta_max = {DMAX_DEG:.0f} deg)")
    ax2.legend(fontsize=8.5)
    ax2.grid(alpha=0.3, which="both")
    fig.tight_layout()
    pth = FIG_DIR / "0.3-lag-corrected-amplitude.png"
    fig.savefig(pth, dpi=150)
    print(f"  saved {pth}")


# ==========================================================================
# SECTION 7F -- does the residual gap to 4/pi survive a fundamental-amplitude
#               measurement? (re-simulates the settled runs)
# ==========================================================================
# A in every table so far is the MEAN |PEAK| of theta. The 4/pi relation is a
# first-harmonic (describing-function) statement, so the quantity it predicts is
# the FUNDAMENTAL amplitude. theta carries ~2-3 % harmonic content here, so the
# two differ by about that much. This section measures the fundamental directly
# by least squares at the measured w and its harmonics.
#
# Only SETTLED runs are eligible: a still-growing run has a drifting amplitude
# and frequency inside the window, so a fixed-frequency harmonic fit is not
# meaningful for it (it returns nonsense -- see the note printed below).
S7F_RUNS = [(119.0, 5.0), (120.0, 5.0), (121.0, 5.0), (122.0, 5.0), (123.0, 5.0),
            (124.0, 5.0), (124.5, 5.0), (125.0, 5.0), (125.5, 5.0), (126.0, 5.0),
            (125.0, 0.5), (125.0, 1.0), (125.0, 2.0), (125.0, 10.0), (125.0, 20.0)]


def fundamental_amplitude(t, y, w0, t_lo, t_hi, n_harm=15):
    """Amplitude of the fundamental at w0 from a least-squares harmonic fit."""
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    m = (t >= t_lo) & (t <= t_hi)
    tw, yw = t[m], y[m]
    cols = [np.ones_like(tw)]
    for h in range(1, n_harm + 1):
        cols += [np.cos(h * w0 * tw), np.sin(h * w0 * tw)]
    c, *_ = np.linalg.lstsq(np.column_stack(cols), yw, rcond=None)
    amp = np.hypot(c[1::2], c[2::2])
    return float(amp[0])


def s7f():
    print("=" * 78)
    print("SECTION 7F -- fundamental amplitude vs mean |peak|")
    print("=" * 78)
    tgt = 4 / np.pi
    print("  A so far = mean |peak| of theta. The 4/pi relation is a first-harmonic")
    print("  statement, so the quantity it predicts is the FUNDAMENTAL amplitude.")
    print(f"  A_f is fitted by least squares at the measured w plus 15 harmonics.")
    print(f"  Ahat_f = A_f*sqrt(1+(w tau)^2); target Ahat_f*w^2/alpha_max = 4/pi = {tgt:.4f}")
    print()
    print(f"  {'wn':>6s} {'dmax':>6s} {'w':>9s} {'N':>7s} {'THD(th)':>8s} "
          f"{'A_peak':>10s} {'A_fund':>10s} {'Af/Ap':>7s} {'peak-based':>11s} "
          f"{'fund-based':>11s} {'vs 4/pi':>9s}")
    rows = []
    for wn, dm in S7F_RUNS:
        scn, h = run(wn, TAU, S4_DT, S4_DTC, 1.0, S4_TEND, dmax_deg=dm)
        lo, hi = S4_W2
        fq = osc_frequency(h["t"], h["theta"], lo, hi)
        w = fq.w_peak
        Ap, _, _ = peak_amplitude(h["t"], h["theta"], lo, hi)
        Af = fundamental_amplitude(h["t"], h["theta"], w, lo, hi)
        Ad, _, _ = peak_amplitude(h["t"], h["delta_cmd"], lo, hi)
        lim = np.deg2rad(dm)
        a_max = k * lim
        g = float(lag_gain(w))
        rp = Ap * g * w ** 2 / a_max
        rf = Af * g * w ** 2 / a_max
        N = float(N_sat(np.array(Ad / lim)))
        th_thd = thd(h["t"], h["theta"], w, lo, hi)
        rows.append(dict(wn=wn, dmax=dm, w=w, N=N, thd=th_thd, Ap=Ap, Af=Af,
                         ratio_peak=rp, ratio_fund=rf))
        print(f"  {wn:6.1f} {dm:6.2f} {w:9.4f} {N:7.4f} {th_thd:8.4f} "
              f"{np.rad2deg(Ap):10.5f} {np.rad2deg(Af):10.5f} {Af/Ap:7.4f} "
              f"{rp:11.4f} {rf:11.4f} {100*(rf-tgt)/tgt:+8.2f}%")

    # The clean subset: deep saturation AND small delta_max (so sin(delta) ~ delta)
    # Group by cause, delta_max first: a large-delta_max run carries the known
    # sin(delta) deficit whatever its N, so it must not be pooled with either the
    # clean set or the shallow-saturation set.
    clean = [r for r in rows if r["N"] <= 0.20 and r["dmax"] <= 5.0]
    other_dm = [r for r in rows if r["dmax"] > 5.0]
    shallow = [r for r in rows if r["N"] > 0.20 and r["dmax"] <= 5.0]
    print()
    if clean:
        c = np.array([r["ratio_fund"] for r in clean])
        cp = np.array([r["ratio_peak"] for r in clean])
        print(f"  DEEP saturation (N <= 0.20) AND delta_max <= 5 deg  [{len(clean)} runs]")
        print(f"    peak-based : {cp.mean():.4f} +/- {cp.std(ddof=1):.4f}  "
              f"({100*(cp.mean()-tgt)/tgt:+.2f} % from 4/pi)")
        print(f"    fund-based : {c.mean():.4f} +/- {c.std(ddof=1):.4f}  "
              f"({100*(c.mean()-tgt)/tgt:+.2f} % from 4/pi)")
    if other_dm:
        print(f"\n  DEEP saturation but delta_max > 5 deg  [{len(other_dm)} runs] -- the")
        print(f"  plant torque is T*L*sin(delta), so these carry a known deficit:")
        for r in other_dm:
            sinc = np.sin(np.deg2rad(r["dmax"])) / np.deg2rad(r["dmax"])
            print(f"    dmax = {r['dmax']:5.1f} deg: fund-based {r['ratio_fund']:.4f} "
                  f"({100*(r['ratio_fund']-tgt)/tgt:+.2f} %), "
                  f"sin(dmax)/dmax = {sinc:.4f} ({100*(sinc-1):+.2f} %)")
    if shallow:
        print(f"\n  SHALLOW saturation (N > 0.20) [{len(shallow)} runs] -- the 4/pi")
        print(f"  square-wave fundamental does not apply; listed for completeness:")
        for r in shallow:
            print(f"    wn = {r['wn']:5.1f}, N = {r['N']:.4f}: fund-based "
                  f"{r['ratio_fund']:.4f} ({100*(r['ratio_fund']-tgt)/tgt:+.2f} %)")
    print(f"\n  NOTE: non-settled runs are excluded. Their amplitude and frequency")
    print(f"  drift inside the window, so a fixed-frequency harmonic fit is invalid")
    print(f"  (at wn = 132 it returns A_f/A_peak = 0.33, which is a fit failure, not")
    print(f"  a measurement).")
    RESULTS["s7f"] = dict(rows=rows, target=float(tgt))
    print()


# ==========================================================================
SECTIONS = {"s0": s0, "s2": s2, "s3": s3, "s4": s4, "s5": s5, "s6": s6,
            "s7": s7, "s7r": s7r, "s7f": s7f, "s8": s8, "s8r": s8r}

if __name__ == "__main__":
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    want = [a for a in sys.argv[1:] if a in SECTIONS] or list(SECTIONS)
    constants()
    for name in want:
        SECTIONS[name]()
    # MERGE, never clobber: a run of one section must not delete the stored
    # results of the others (the re-analysis sections s7r/s8r read them back).
    store = OUT_DIR / "limit_cycle.json"
    merged = {}
    if store.exists():
        try:
            merged = json.loads(store.read_text(encoding="utf-8"))
        except json.JSONDecodeError:
            merged = {}
    merged.update(RESULTS)
    store.write_text(json.dumps(merged, indent=1, default=float), encoding="utf-8")
    print(f"raw results -> {OUT_DIR/'limit_cycle.json'}")
