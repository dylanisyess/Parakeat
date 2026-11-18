"""
Phase 0.3 convergence study -- the main scientific check of the phase.

QUESTION. When the simulator says something about the servo-lag loop, is that
(1) converged (independent of the plant integration step dt), and (2) the RIGHT
answer for the model we meant to build?  Passing regression tests answers
neither: they only show the code still gives the same numbers.

WHAT IS HELD FIXED (one-variable discipline). Gains (pole placement from wn,
zeta), servo tau = 10.6 ms, plant parameters, model structure, and the
controller: 1 kHz (Tc = 1 ms), zero-order hold on the command, measurement and
command at the same instant (no extra compute delay -- this is what
pitch_1dof.simulate() does: the controller reads the state at the top of the
step and the servo/plant use that command on the same step).
ONLY the plant step dt = Tc/N varies, N = 1, 2, 4, 8, 16, 32. Every dt divides
Tc exactly (asserted below on every run: simulate() now raises otherwise, and
we additionally assert the realised decimation equals N).

THE INDEPENDENT PREDICTION ("exact sampled linear model"). States
x = [theta, omega, delta_servo], continuous dynamics
    theta' = omega,  omega' = k*delta_servo,  delta_servo' = (u - delta_servo)/tau
with u = -Kp*theta - Kd*omega computed from x(t_k) and HELD over [t_k, t_k+Tc).
Exact ZOH discretisation: Ad = e^{A Tc}, Bd = int_0^Tc e^{As} ds B, closed loop
Phi = Ad - Bd K. Per-sample growth = max|eig(Phi)|; sigma = ln(max|z|)/Tc.
Between samples the exact solution is x(t_k+s) = e^{As} x_k + Gamma(s) u_k, which
exact_trajectory() can evaluate on any sub-grid; the study itself uses the
controller instants only, because that is the measurement convention: every
metric and fit (sim AND exact) is read at t_k = k*Tc. This uses
small-angle sin(delta) ~ delta; amplitudes below keep |delta| < 1e-3 deg so that
the neglected term is < 1e-10 relative.

WHAT THE SIM IS EXPECTED TO DO. The plant integrator is semi-implicit Euler
(omega then theta) with the servo advanced first by its exact one-step update,
so the scheme is FIRST ORDER: every error should halve as dt halves (observed
order p -> 1). Its limit as dt -> 0 should be the exact sampled model above,
because the controller/ZOH timing is exact at every dt (commands only change on
substep boundaries).

CASES
  (a) baseline gains wn = 6, zeta = 0.7, theta0 = 0.01 deg, 4 s.
      Metrics: overshoot fraction, 2 % settling time, per-sample decay rate of
      the identified map, trajectory error at controller instants.
  (b) gains 1 % inside and 1 % outside the exact sampled boundary
      wn_c = 116.2915 rad/s (bisection on the spectral radius of Phi), theta0 =
      1e-5 deg, 12 s. Metrics: growth rate sigma measured two independent ways
      -- (i) envelope fit of the time-domain trajectory (lc_tools.envelope_fit,
      status-checked), (ii) eigenvalues of the sim's own one-period map,
      identified from three basis runs of length Tc -- and the sim's own
      stability boundary (bisection on (ii)).
  The clamp must never activate: the exact clamp-tick counter is asserted 0.

PRE-REGISTERED TOLERANCES (fixed before the study was run; see TOL below)
  T1 self-convergence: observed order p from the three finest levels within
     [0.85, 1.15] for every metric (theory: 1).
  T2 correct limit: first-order Richardson value R = 2 m(Tc/32) - m(Tc/16)
     agrees with the exact prediction to 0.1 % relative for map/boundary
     quantities and case-(a) metrics; 2 % for the time-domain envelope sigma
     (finite window, non-dominant modes, fit noise).
  T3 classification: at the finest dt AND for R, sign(sigma_sim) ==
     sign(ln max|z|) on both sides of the boundary; time-domain fits must be
     status OK and growth_class GROWING / DECAYING (never INDETERMINATE).
  PRODUCTION dt: the largest level whose raw error is <= 0.5 % for every
     case-(a) metric and for the sim's own stability boundary.
  If T1 passes but T2 fails, the model and the analysis disagree (a timing or
  lag mismatch, not numerical error) and the study says so instead of tuning.

Run:  python sim/phase03_convergence.py      (~3 min on 8 cores)
Output: TVC_Rocket_Notes/results/phase-0.3/convergence.json
        TVC_Rocket_Notes/figures/0.3-convergence.png
"""

import json
import platform
import subprocess
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from pitch_1dof import (Scenario, simulate, k, error_metrics, clamp_tick_count, controller_samples,
                        gains_from_pole_placement)
from lc_tools import (zoh_discretize, expm_taylor, sampled_closed_loop, sampled_boundary,
                      envelope_fit, growth_class, OK, GROWING, DECAYING)

REPO = Path(__file__).resolve().parent.parent
RES = REPO / "TVC_Rocket_Notes" / "results" / "phase-0.3" / "convergence.json"
FIG = REPO / "TVC_Rocket_Notes" / "figures" / "0.3-convergence.png"

TC = 0.001
TAU = 0.0106
ZETA = 0.7
LEVELS = [1, 2, 4, 8, 16, 32]          # dt = TC / N
THEORY_ORDER = 1.0
TOL = dict(order_lo=0.85, order_hi=1.15, limit_rel=1e-3, limit_rel_envelope=2e-2,
           production_rel=5e-3)
CASE_A = dict(wn=6.0, theta0_deg=0.01, t_end=4.0, band_rel=0.02)
CASE_B = dict(offset=0.01, theta0_deg=1e-5, t_end=12.0, t_skip=0.3)
C_BLUE, C_ORANGE, C_K = "#3D71C9", "#C96A28", "#222222"


# ---------------------------------------------------------------------------
# Exact sampled-data prediction
# ---------------------------------------------------------------------------
def plant(wn):
    Kp, Kd = gains_from_pole_placement(wn, ZETA)
    A = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, k], [0.0, 0.0, -1.0 / TAU]])
    B = np.array([[0.0], [0.0], [1.0 / TAU]])
    K = np.array([[Kp, Kd, 0.0]])
    return A, B, K


def exact_trajectory(wn, theta0_rad, t_end, n_sub=1024):
    """Exact ZOH closed-loop trajectory on a grid Tc/n_sub (states AFTER t=0
    plus the initial state). Returns (t, X) with X shape (len(t), 3)."""
    A, B, K = plant(wn)
    sub = [zoh_discretize(A, B, j * TC / n_sub) for j in range(1, n_sub + 1)]
    Ads = np.stack([s[0] for s in sub])            # (n_sub, 3, 3)
    Bds = np.stack([s[1][:, 0] for s in sub])      # (n_sub, 3)
    n_per = int(round(t_end / TC))
    X = np.empty((n_per * n_sub + 1, 3))
    x = np.array([theta0_rad, 0.0, 0.0])
    X[0] = x
    for kk in range(n_per):
        u = float(-(K @ x)[0])
        blk = Ads @ x + Bds * u                    # (n_sub, 3)
        X[1 + kk * n_sub: 1 + (kk + 1) * n_sub] = blk
        x = blk[-1]
    t = np.arange(len(X)) * (TC / n_sub)
    return t, X


def exact_rho(wn):
    ev = np.linalg.eigvals(sampled_closed_loop(wn, ZETA, TC, TAU, k))
    return float(np.abs(ev).max())


def zoh_closed_form(t):
    """Closed-form ZOH matrices for this plant (independent of expm_taylor).

    A has a double eigenvalue at 0 with a Jordan block (theta'=omega,
    omega'=k*delta) plus a = -1/tau, so it is NOT diagonalisable and an
    eigendecomposition check would be wrong. Integrating the chain directly:
        Ad = [[1, t, k*(e^{at}-1-a t)/a^2],
              [0, 1, k*(e^{at}-1)/a      ],
              [0, 0, e^{at}              ]]
        Bd = (1/tau) * [k*((e^{at}-1)/a - t - a t^2/2)/a^2,
                        k*((e^{at}-1)/a - t)/a,
                        (e^{at}-1)/a]
    """
    a = -1.0 / TAU
    E = np.exp(a * t)
    Ad = np.array([[1.0, t, k * (E - 1 - a * t) / a ** 2],
                   [0.0, 1.0, k * (E - 1) / a],
                   [0.0, 0.0, E]])
    Bd = (1.0 / TAU) * np.array([k * ((E - 1) / a - t - a * t ** 2 / 2) / a ** 2,
                                 k * ((E - 1) / a - t) / a,
                                 (E - 1) / a])
    return Ad, Bd


def check_expm():
    """Max relative mismatch between zoh_discretize (expm_taylor) and the
    closed form, over sub-step and full-period horizons."""
    A, B, _ = plant(6.0)
    worst = 0.0
    for t in (TC / 1024, TC / 32, TC / 7, TC):
        Ad, Bd = zoh_discretize(A, B, t)
        Ac, Bc = zoh_closed_form(t)
        worst = max(worst,
                    float(np.abs(Ad - Ac).max() / np.abs(Ac).max()),
                    float(np.abs(Bd[:, 0] - Bc).max() / np.abs(Bc).max()))
    return worst


# ---------------------------------------------------------------------------
# Simulator runs (top-level functions so multiprocessing can pickle them)
# ---------------------------------------------------------------------------
def _scn(wn, N, theta0_deg=0.0, omega0_deg=0.0, dsv0_deg=0.0, t_end=TC, h=TC, tau=TAU,
         zeta=ZETA):
    return Scenario(name="conv", theta0_deg=theta0_deg, omega0_deg=omega0_deg,
                    delta_servo0_deg=dsv0_deg, wn=wn, zeta=zeta, Ki=0.0,
                    antiwindup="none", tau_servo=tau, dt=h / N, dt_ctrl=h, t_end=t_end)


def _checked_sim(scn, N):
    h = simulate(scn)
    assert h["meta"]["decim"] == N, "controller updates must land on substep boundaries"
    assert abs(h["meta"]["dt_ctrl"] - scn.dt_ctrl) < 1e-15, h["meta"]
    assert clamp_tick_count(h) == 0, "clamp activated in a linear-convergence run"
    return h


def map_identify(wn, N, eps_deg=1e-6, h=TC, tau=TAU, zeta=ZETA):
    """The sim's own one-controller-period map M (x_{k+1} = M x_k), measured by
    running simulate() for exactly one period h from each basis state.
    Linear by construction: eps_deg = 1e-6 keeps |delta| ~ 1e-8 rad, so the
    sin(delta) ~ delta error is ~1e-17 relative and the clamp is never near."""
    M = np.zeros((3, 3))
    for j, ic in enumerate(((eps_deg, 0, 0), (0, eps_deg, 0), (0, 0, eps_deg))):
        hh = _checked_sim(_scn(wn, N, *ic, t_end=h, h=h, tau=tau, zeta=zeta), N)
        assert hh["meta"]["n_steps"] == N
        M[:, j] = [hh["theta"][-1], hh["omega"][-1], hh["delta_servo"][-1]]
    return M / np.deg2rad(eps_deg)


def sim_rho(wn, N, h=TC, tau=TAU, zeta=ZETA):
    return float(np.abs(np.linalg.eigvals(map_identify(wn, N, h=h, tau=tau, zeta=zeta))).max())


def sim_boundary(N, lo=100.0, hi=150.0, iters=48, h=TC, tau=TAU, zeta=ZETA):
    """wn where the SIM's identified one-period map has spectral radius 1."""
    assert sim_rho(lo, N, h, tau, zeta) < 1.0 <= sim_rho(hi, N, h, tau, zeta), "bad bracket"
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        if sim_rho(mid, N, h, tau, zeta) < 1.0:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def job_case_a(N):
    p = CASE_A
    h = _checked_sim(_scn(p["wn"], N, theta0_deg=p["theta0_deg"], t_end=p["t_end"]), N)
    t_k, th_k = controller_samples(h, "theta")       # the measurement convention
    m = error_metrics(t_k, th_k, band_rel=p["band_rel"])
    rho = sim_rho(p["wn"], N)
    return dict(N=N, dt=TC / N, overshoot_frac=m["overshoot_frac"], t_settle=m["t_settle"],
                sigma_map=float(np.log(rho) / TC), theta_k=th_k.tolist(),
                clip_ticks=clamp_tick_count(h))


def job_case_b(args):
    wn, N = args
    p = CASE_B
    h = _checked_sim(_scn(wn, N, theta0_deg=p["theta0_deg"], t_end=p["t_end"]), N)
    t_k, th_k = controller_samples(h, "theta")
    f = envelope_fit(t_k, th_k, t_lo=p["t_skip"])
    rho = sim_rho(wn, N)
    return dict(wn=wn, N=N, dt=TC / N, sigma_env=f.sigma, sigma_env_se=f.sigma_se,
                env_status=f.status, env_class=growth_class(f), env_r2=f.r2,
                env_peaks=f.n_peaks, sigma_map=float(np.log(rho) / TC),
                clip_ticks=clamp_tick_count(h),
                max_cmd_over_lim=float(np.abs(h["delta_cmd"]).max() / np.deg2rad(5.0)))


def job_boundary(N):
    return dict(N=N, dt=TC / N, wn_boundary=sim_boundary(N))


# ---------------------------------------------------------------------------
# Convergence arithmetic
# ---------------------------------------------------------------------------
def orders(vals):
    """Observed orders p_j = log2(|m_j - m_{j+1}| / |m_{j+1} - m_{j+2}|) for a
    dt-halving sequence."""
    v = np.asarray(vals, float)
    d = np.abs(np.diff(v))
    with np.errstate(divide="ignore", invalid="ignore"):
        return (np.log2(d[:-1] / d[1:])).tolist()


def richardson(vals):
    """First-order Richardson from the two finest levels: R = 2 m(h/2) - m(h)."""
    return float(2 * vals[-1] - vals[-2])


def rel(a, b):
    return abs(a - b) / abs(b)


def series_report(name, vals, exact, tol_limit):
    p = orders(vals)
    R = richardson(vals)
    p_fin = p[-1]
    errs = [rel(v, exact) for v in vals]
    r = dict(metric=name, values=list(map(float, vals)), exact=float(exact),
             rel_err=errs, observed_orders=p, order_finest=p_fin,
             richardson=R, richardson_rel_err=rel(R, exact),
             T1_pass=bool(TOL["order_lo"] <= p_fin <= TOL["order_hi"]),
             T2_pass=bool(rel(R, exact) <= tol_limit))
    print(f"  {name:28s} exact {exact:+.7g}")
    for N, v, e in zip(LEVELS, vals, errs):
        print(f"      dt=Tc/{N:<3d} {v:+.7g}   rel err {100*e:8.4f} %")
    print(f"      observed orders {['%.3f' % x for x in p]}  (theory {THEORY_ORDER})"
          f"  -> T1 {'PASS' if r['T1_pass'] else 'FAIL'}")
    print(f"      Richardson {R:+.7g}  rel err {100*r['richardson_rel_err']:.4f} % "
          f"(tol {100*tol_limit:.2g} %) -> T2 {'PASS' if r['T2_pass'] else 'FAIL'}")
    return r


def git_rev():
    try:
        rev = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=REPO, text=True).strip()
        dirty = bool(subprocess.check_output(["git", "status", "--porcelain", "--", "sim"],
                                             cwd=REPO, text=True).strip())
        return rev, dirty
    except Exception:                                    # pragma: no cover
        return "unknown", None


# ---------------------------------------------------------------------------
def main():
    t0 = time.time()
    wn_c, w_ring = sampled_boundary(ZETA, TC, TAU, k)
    wn_in, wn_out = wn_c * (1 - CASE_B["offset"]), wn_c * (1 + CASE_B["offset"])
    expm_err = check_expm()
    print("=" * 78)
    print("PHASE 0.3 CONVERGENCE STUDY  (Tc = 1 ms ZOH fixed; only plant dt varies)")
    print("=" * 78)
    print(f"  exact sampled boundary wn_c = {wn_c:.6f} rad/s (ringing {w_ring:.4f} rad/s)")
    print(f"  expm_taylor ZOH vs closed form: max relative diff = {expm_err:.2e}")
    assert expm_err < 1e-9, "exact-prediction machinery disagrees with closed form"
    print(f"  near-boundary gains: inside {wn_in:.4f}, outside {wn_out:.4f} rad/s")
    # Divisibility: simulate() raises on a non-integer Tc/dt, and every run in
    # _checked_sim() asserts the realised decimation == N and period == Tc.
    for N in LEVELS:
        assert abs(round(TC / (TC / N)) - N) == 0

    with Pool() as pool:
        a_rows = pool.map(job_case_a, LEVELS)
        b_rows = pool.map(job_case_b, [(w, N) for w in (wn_in, wn_out) for N in LEVELS])
        bnd_rows = pool.map(job_boundary, LEVELS)

    # ---- exact predictions ------------------------------------------------
    p = CASE_A
    # exact sampled sequence x_{k+1} = Phi x_k at the controller instants
    t_ex, X_ex = exact_trajectory(p["wn"], np.deg2rad(p["theta0_deg"]), p["t_end"], n_sub=1)
    m_ex = error_metrics(t_ex, X_ex[:, 0], band_rel=p["band_rel"])
    th_k_exact = X_ex[:, 0]
    sig_ex = {w: np.log(exact_rho(w)) / TC for w in (p["wn"], wn_in, wn_out)}

    results = dict(case_a={}, case_b={}, boundary={})
    print("\n--- Case (a): baseline wn = 6, zeta = 0.7, theta0 = 0.01 deg ---")
    assert all(r["clip_ticks"] == 0 for r in a_rows)
    ra = results["case_a"]
    ra["overshoot_frac"] = series_report("overshoot / |e0|", [r["overshoot_frac"] for r in a_rows],
                                         m_ex["overshoot_frac"], TOL["limit_rel"])
    ra["t_settle"] = series_report("2% settling time (s)", [r["t_settle"] for r in a_rows],
                                   m_ex["t_settle"], TOL["limit_rel"])
    ra["sigma_map"] = series_report("sigma = ln max|z| / Tc (1/s)", [r["sigma_map"] for r in a_rows],
                                    sig_ex[p["wn"]], TOL["limit_rel"])
    traj = [float(np.abs(np.array(r["theta_k"]) - th_k_exact).max() / np.deg2rad(p["theta0_deg"]))
            for r in a_rows]
    po = orders(traj)
    ra["traj_err"] = dict(values=traj, observed_orders=po,
                          T1_pass=bool(TOL["order_lo"] <= po[-1] <= TOL["order_hi"]))
    print(f"  max |theta_sim - theta_exact| at controller instants / theta0:")
    print("      " + "  ".join(f"Tc/{N}: {v:.3e}" for N, v in zip(LEVELS, traj)))
    print(f"      observed orders {['%.3f' % x for x in po]} -> T1 "
          f"{'PASS' if ra['traj_err']['T1_pass'] else 'FAIL'}  (exact limit is 0 by construction)")

    print("\n--- Case (b): 1 % inside / outside the exact sampled boundary ---")
    rb = results["case_b"]
    for w, side in ((wn_in, "inside"), (wn_out, "outside")):
        rows = [r for r in b_rows if r["wn"] == w]
        assert all(r["clip_ticks"] == 0 for r in rows), "clamp activated"
        print(f"  [{side}] wn = {w:.4f}, exact sigma = {sig_ex[w]:+.6f} 1/s, "
              f"exact max|z| = {exact_rho(w):.9f}; max|cmd|/lim over runs = "
              f"{max(r['max_cmd_over_lim'] for r in rows):.2e}, clamp ticks = 0")
        d = dict(wn=w, rows=rows)
        d["sigma_map"] = series_report(f"{side}: sigma from sim map", [r["sigma_map"] for r in rows],
                                       sig_ex[w], TOL["limit_rel"])
        d["sigma_env"] = series_report(f"{side}: sigma envelope fit", [r["sigma_env"] for r in rows],
                                       sig_ex[w], TOL["limit_rel_envelope"])
        print("      envelope fit status/class per level: " + ", ".join(
            f"Tc/{r['N']}:{r['env_status']}/{r['env_class']}" for r in rows))
        want = GROWING if sig_ex[w] > 0 else DECAYING
        fin = rows[-1]
        d["T3_finest"] = bool(np.sign(fin["sigma_map"]) == np.sign(sig_ex[w])
                              and fin["env_status"] == OK and fin["env_class"] == want)
        d["T3_richardson"] = bool(np.sign(d["sigma_map"]["richardson"]) == np.sign(sig_ex[w])
                                  and np.sign(d["sigma_env"]["richardson"]) == np.sign(sig_ex[w]))
        d["misclassified_levels"] = [r["N"] for r in rows if r["env_class"] != want]
        print(f"      T3 classification: finest dt {'PASS' if d['T3_finest'] else 'FAIL'}, "
              f"Richardson {'PASS' if d['T3_richardson'] else 'FAIL'}; levels whose time-domain "
              f"class disagrees with exact: {['Tc/%d' % n for n in d['misclassified_levels']]}")
        rb[side] = d

    print("\n--- Sim's own stability boundary (bisection on the identified map) ---")
    results["boundary"] = series_report("boundary wn (rad/s)", [r["wn_boundary"] for r in bnd_rows],
                                        wn_c, TOL["limit_rel"])

    # ---- production dt ----------------------------------------------------
    def raw_ok(i):
        checks = [ra["overshoot_frac"], ra["t_settle"], ra["sigma_map"], results["boundary"]]
        return all(c["rel_err"][i] <= TOL["production_rel"] for c in checks)
    prod_i = next((i for i in range(len(LEVELS)) if raw_ok(i)), None)
    prod = None if prod_i is None else LEVELS[prod_i]
    print(f"\n  PRODUCTION dt: largest level with every raw error <= "
          f"{100*TOL['production_rel']:.1f} %: "
          + ("none in ladder" if prod is None else f"Tc/{prod} = {TC/prod*1e6:.3f} us"))

    all_T1 = all(r["T1_pass"] for r in (ra["overshoot_frac"], ra["t_settle"], ra["sigma_map"],
                                         ra["traj_err"], results["boundary"],
                                         rb["inside"]["sigma_map"], rb["outside"]["sigma_map"],
                                         rb["inside"]["sigma_env"], rb["outside"]["sigma_env"]))
    all_T2 = all(r["T2_pass"] for r in (ra["overshoot_frac"], ra["t_settle"], ra["sigma_map"],
                                         results["boundary"],
                                         rb["inside"]["sigma_map"], rb["outside"]["sigma_map"],
                                         rb["inside"]["sigma_env"], rb["outside"]["sigma_env"]))
    all_T3 = all(rb[s]["T3_finest"] and rb[s]["T3_richardson"] for s in ("inside", "outside"))
    verdict = dict(T1_self_convergence=all_T1, T2_correct_limit=all_T2,
                   T3_classification=all_T3)
    print(f"\n  VERDICT: T1 {'PASS' if all_T1 else 'FAIL'} | T2 {'PASS' if all_T2 else 'FAIL'}"
          f" | T3 {'PASS' if all_T3 else 'FAIL'}")
    if all_T1 and not all_T2:
        print("  T1 passes but T2 fails: MODEL MISMATCH between simulator and analysis.")

    rev, dirty = git_rev()
    out = dict(
        generated_by="python sim/phase03_convergence.py", source_revision=rev,
        sim_dir_dirty_vs_revision=dirty, python=platform.python_version(),
        numpy=np.__version__, runtime_s=round(time.time() - t0, 1),
        config=dict(Tc=TC, controller="PD, ZOH, measurement and command at t_k, no compute delay",
                    tau=TAU, zeta=ZETA, k=k, levels_N=LEVELS, dt=[TC / N for N in LEVELS],
                    case_a=CASE_A, case_b=dict(CASE_B, wn_in=wn_in, wn_out=wn_out),
                    metric_sampling="controller instants t_k = k*Tc (pitch_1dof.controller_samples)", seeds="none (deterministic)"),
        tolerances=TOL, theory_order=THEORY_ORDER,
        exact=dict(wn_boundary=wn_c, ringing=w_ring, expm_check_max_abs=expm_err,
                   sigma=dict(baseline=sig_ex[CASE_A["wn"]], inside=sig_ex[wn_in],
                              outside=sig_ex[wn_out]),
                   case_a_metrics=m_ex),
        results=results, production=dict(N=prod, dt=None if prod is None else TC / prod),
        verdict=verdict)
    for r in a_rows:                     # keep the json small
        r.pop("theta_k")
    out["results"]["case_a"]["rows"] = a_rows
    RES.parent.mkdir(parents=True, exist_ok=True)
    RES.write_text(json.dumps(out, indent=1, default=float) + "\n", encoding="utf-8")
    print(f"  saved {RES.relative_to(REPO)}")
    plot(out)
    return 0 if (all_T1 and all_T2 and all_T3) else 1


def plot(out):
    r = out["results"]
    dts = np.array(out["config"]["dt"]) * 1e6
    fig, axes = plt.subplots(1, 3, figsize=(16, 5.2))

    ax = axes[0]
    for key, lbl, c, mk in (("overshoot_frac", "overshoot / |e0|", C_BLUE, "o"),
                            ("t_settle", "2 % settling time", C_ORANGE, "s"),
                            ("sigma_map", "decay rate ln|z|/Tc", C_K, "^")):
        ax.loglog(dts, np.array(r["case_a"][key]["rel_err"]) * 100, marker=mk, ms=8,
                  lw=2, color=c, label=lbl)
    ax.loglog(dts, np.array(r["case_a"]["traj_err"]["values"]) * 100, marker="D", ms=8, lw=2,
              ls="--", color="0.45", label="trajectory error at t_k (/theta0)")
    ax.loglog(dts, 0.5 * dts / dts[0] * 100 * r["case_a"]["t_settle"]["rel_err"][0] / 0.5,
              color="0.7", lw=1, ls=":", label="slope 1 (first order)")
    ax.axhline(100 * out["tolerances"]["production_rel"], color="0.3", lw=0.8, ls="-.")
    ax.text(dts[-1], 100 * out["tolerances"]["production_rel"] * 1.15, "0.5 % production tol",
            fontsize=8, color="0.3")
    ax.set_xlabel("plant step dt (us)   [controller fixed at 1 kHz]")
    ax.set_ylabel("error vs exact sampled model (%)")
    ax.set_title("(a) baseline wn = 6: all metrics converge at first order")
    ax.legend(fontsize=8, loc="lower right"); ax.grid(alpha=0.3, which="both")

    ax = axes[1]
    for side, c, mk in (("inside", C_BLUE, "o"), ("outside", C_ORANGE, "s")):
        d = r["case_b"][side]
        ax.semilogx(dts, d["sigma_map"]["values"], marker=mk, ms=8, lw=2, color=c,
                    label=f"{side} (wn = {d['wn']:.2f}): sim map")
        ax.semilogx(dts, d["sigma_env"]["values"], marker=mk, ms=10, lw=0, mfc="none",
                    mec=c, mew=1.5, label=f"{side}: time-domain envelope fit (overlaps map)")
        ax.axhline(d["sigma_map"]["exact"], color=c, lw=1, ls="--")
    ax.axhline(0, color=C_K, lw=0.8)
    ax.set_xlabel("plant step dt (us)")
    ax.set_ylabel("growth rate sigma (1/s)   dashed = exact ln max|z| / Tc")
    ax.set_title("(b) +/-1 % about the exact boundary: coarse dt\nmisclassifies the unstable side as decaying")
    ax.legend(fontsize=8, loc="lower left"); ax.grid(alpha=0.3, which="both")

    ax = axes[2]
    b = r["boundary"]
    ax.loglog(dts, np.array(b["rel_err"]) * 100, marker="o", ms=8, lw=2, color=C_BLUE,
              label="sim's own boundary vs exact 116.2915")
    ax.loglog(dts, 100 * b["rel_err"][0] * dts / dts[0], color="0.7", lw=1, ls=":",
              label="slope 1")
    ax.axhline(100 * out["tolerances"]["production_rel"], color="0.3", lw=0.8, ls="-.")
    for x, v, w in zip(dts, b["rel_err"], b["values"]):
        ax.annotate(f"{w:.2f}", (x, v * 100), textcoords="offset points",
                    xytext=(-38, 4) if x == dts[0] else (6, -3), fontsize=7.5, color="0.25")
    ax.set_xlabel("plant step dt (us)")
    ax.set_ylabel("sim boundary error vs exact (%)  (sim is always too optimistic)")
    ax.set_title(f"Boundary bias is O(dt): +{100*b['rel_err'][0]:.1f} % at dt = Tc;\n"
                 f"Richardson -> {b['richardson']:.3f} rad/s")
    ax.legend(fontsize=8, loc="lower right"); ax.grid(alpha=0.3, which="both")
    fig.tight_layout()
    fig.savefig(FIG, dpi=150)
    print(f"  saved {FIG.relative_to(REPO)}")


if __name__ == "__main__":
    sys.exit(main())
