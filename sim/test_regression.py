"""
Regression harness -- runs the load-bearing Phase 0.2/0.3 assertions with NO
plotting, so a savefig error can never again shadow them (it did: the 0.2
baseline asserts lived after a plot call that crashed on a missing figures/
folder, so on a clean checkout they never executed -- see decisions/servo-lag.md).

Run:  python sim/test_regression.py     (exit 0 = all green, 1 = a failure)
      python sim/test_regression.py -v  (also print every measured value)

The Phase 0.3 nonlinear scenarios at the bottom pin the numbers the
limit-cycle characterisation rests on. They are deliberately cheap (a few
seconds total): the expensive sweeps live in sim/limit_cycle.py.
"""

import sys
import dataclasses
import numpy as np

from pitch_1dof import Scenario, simulate, BASELINE_PD_10, k
from recoverable_envelope import BASE as ENV_BASE, classify
from lc_tools import (envelope_fit, log_decrement, osc_frequency, peak_amplitude,
                      sampled_boundary, refined_peaks)

VERBOSE = "-v" in sys.argv
TAU = 0.0106
ZETA = 0.7


def _check(results, name, ok, detail=""):
    results.append(ok)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}  {detail}")


def _run(wn, theta0_deg, t_end, dt=0.0002, dt_ctrl=0.001, tau=TAU, dmax=5.0):
    """PD-only run (Ki = 0) -- the clamp is the only nonlinearity."""
    return simulate(Scenario(
        name="reg", theta0_deg=theta0_deg, wn=wn, zeta=ZETA, Ki=0.0,
        antiwindup="none", gimbal_limit_deg=dmax, tau_servo=tau,
        t_end=t_end, dt=dt, dt_ctrl=dt_ctrl))


def main():
    results = []
    print("=== Phase 0.2 regression (servo disabled, tau_servo=0) ===")
    h = simulate(BASELINE_PD_10)
    peak = np.rad2deg(np.abs(h["delta_cmd"]).max())
    _check(results, "A1 baseline never saturates (cmd==act)",
           np.allclose(h["delta_cmd"], h["delta_act"]))
    _check(results, "A2 baseline peak cmd == 2.6133 deg",
           abs(peak - 2.6133) < 1e-3, f"(measured {peak:.4f})")
    _check(results, "A3 baseline settles to ~0",
           abs(np.rad2deg(h["theta"][-1])) < 1e-3,
           f"(theta_end {np.rad2deg(h['theta'][-1]):.2e} deg)")
    scn = dataclasses.replace(ENV_BASE, theta0_deg=10.0, omega0_deg=0.0)
    _check(results, "A4 envelope (theta0=10, omega0=0) RECOVERED",
           bool(classify(simulate(scn), scn.dt)))

    print("=== Phase 0.3 invariants ===")
    # tau=0 must be an exact passthrough for BOTH servo orderings (they are the
    # no-lag reference, and 0.2 must be reproducible from either).
    same_all = True
    for base in (BASELINE_PD_10,
                 dataclasses.replace(BASELINE_PD_10, theta0_deg=30.0),
                 dataclasses.replace(BASELINE_PD_10, theta0_deg=30.0, Ki=0.3,
                                     bias_torque=0.2, antiwindup="conditional",
                                     t_end=5.0)):
        a = simulate(dataclasses.replace(base, tau_servo=0.0, servo_order="clamp_then_lag"))
        b = simulate(dataclasses.replace(base, tau_servo=0.0, servo_order="lag_then_clamp"))
        same_all &= all(np.array_equal(a[key], b[key])
                        for key in ("theta", "delta_act", "i_term"))
    _check(results, "B1 tau=0: both servo orderings identical", same_all)
    # dt_plant <= tau/10 guard must fire.
    try:
        simulate(Scenario(name="g", tau_servo=0.005, dt=0.001))
        _check(results, "B2 dt<=tau/10 guard raises", False)
    except ValueError:
        _check(results, "B2 dt<=tau/10 guard raises", True)
    # delta_servo0_deg must default to the old behaviour exactly.
    a = simulate(dataclasses.replace(BASELINE_PD_10, tau_servo=TAU, dt=0.0005))
    b = simulate(dataclasses.replace(BASELINE_PD_10, tau_servo=TAU, dt=0.0005,
                                     delta_servo0_deg=0.0))
    _check(results, "B3 delta_servo0_deg=0 is bit-identical to the default",
           np.array_equal(a["theta"], b["theta"]))

    print("=== Phase 0.3 measurement tooling (lc_tools) ===")
    # Analytic signals with known answers -- if these drift, every number in
    # limit_cycle.py drifts with them.
    t = np.arange(0, 6, 0.0005)
    for sig in (-2.0, 0.0, 1.5):
        y = 0.37 + 3.0 * np.exp(sig * t) * np.sin(120 * t + 0.4)
        f = envelope_fit(t, y, t_lo=0.2)
        _check(results, f"C1 envelope_fit recovers sigma = {sig:+.1f} through a DC offset",
               abs(f.sigma - sig) < 1e-4 and f.r2 > 0.999 if sig != 0 else abs(f.sigma) < 1e-6,
               f"(got {f.sigma:+.6f})")
    _check(results, "C2 envelope_fit refuses to fabricate on too few peaks",
           not envelope_fit(np.arange(0, 0.05, 0.0005),
                            np.sin(120 * np.arange(0, 0.05, 0.0005))).ok)
    wn_t, z_t = 50.0, 0.1
    tt = np.arange(0, 8, 0.0002)
    yy = np.exp(-z_t * wn_t * tt) * np.cos(wn_t * np.sqrt(1 - z_t ** 2) * tt)
    ld = log_decrement(tt, yy)
    _check(results, "C3 log_decrement recovers zeta = 0.100",
           abs(ld.zeta - z_t) < 1e-4, f"(got {ld.zeta:.6f} over n={ld.n_cycles} cycles)")
    fq = osc_frequency(tt, 2.0 * np.sin(19.5 * tt) + 0.3)
    _check(results, "C4 osc_frequency recovers w = 19.5 rad/s",
           abs(fq.w_peak - 19.5) < 1e-3 and abs(fq.w_fft - 19.5) < 0.02,
           f"(peak {fq.w_peak:.5f}, fft {fq.w_fft:.4f})")
    # Exact sampled-data boundary: closed forms it must reproduce.
    #   tau = 0, zeta < 0.5 -> 4*zeta/dt ;  zeta > 0.5 -> 1/(zeta*dt)
    b04, _ = sampled_boundary(0.4, 1 / 600.0, 0.0, k)
    b07, _ = sampled_boundary(0.7, 1 / 600.0, 0.0, k)
    _check(results, "C5 sampled_boundary(tau=0, zeta=0.4) == 4*zeta/dt",
           abs(b04 - 4 * 0.4 * 600) < 1e-3, f"(got {b04:.4f} vs {4*0.4*600:.4f})")
    _check(results, "C6 sampled_boundary(tau=0, zeta=0.7) == 1/(zeta*dt)",
           abs(b07 - 600 / 0.7) < 1e-3, f"(got {b07:.4f} vs {600/0.7:.4f})")

    print("=== Phase 0.3 nonlinear scenarios (PD only, Ki=0, clamp is the only nonlinearity) ===")
    bnd, _ = sampled_boundary(ZETA, 0.001, TAU, k)
    _check(results, "D1 onset at the nominal 1 kHz config == 116.29 rad/s",
           abs(bnd - 116.2915) < 0.01, f"(got {bnd:.4f}; 2*zeta/tau would be "
           f"{2*ZETA/TAU:.2f}, 2*zeta/(tau+dt/2) would be {2*ZETA/(TAU+0.0005):.2f})")

    # D2: below the boundary, even a 30 deg kick decays to nothing.
    h = _run(110.0, 30.0, 40.0)
    A_end, _, _ = peak_amplitude(h["t"], h["theta"], 36.0)
    sg = envelope_fit(h["t"], h["theta"], 1.0).sigma
    _check(results, "D2 wn=110 (below onset): theta0=30 deg decays, sigma < 0",
           sg < -0.5 and np.rad2deg(A_end) < 1e-6,
           f"(sigma {sg:+.4f}, A_end {np.rad2deg(A_end):.2e} deg)")

    # D3: a non-saturating IC above the boundary grows, and the growth rate is
    # amplitude-independent while the clamp stays inactive (linear regime).
    sgs = [envelope_fit(_run(120.0, th0, 20.0)["t"],
                        _run(120.0, th0, 20.0)["theta"], 1.0).sigma
           for th0 in (1e-4, 1e-3, 1e-2)]
    _check(results, "D3 wn=120: sigma > 0 and independent of theta0 while unsaturated",
           all(x > 0 for x in sgs) and (max(sgs) - min(sgs)) < 1e-4,
           f"(sigmas {[f'{x:+.5f}' for x in sgs]})")

    # D4: the settled limit cycle at wn=125 -- amplitude, frequency, and the
    # fact that it is periodic to machine precision.
    h = _run(125.0, 1.0, 200.0, dt=0.0001)
    A, _, _ = peak_amplitude(h["t"], h["theta"], 150.0, 200.0)
    fq = osc_frequency(h["t"], h["theta"], 150.0, 200.0)
    sg = envelope_fit(h["t"], h["theta"], 150.0, 200.0).sigma
    _check(results, "D4a wn=125 limit cycle amplitude == 0.396511 deg",
           abs(np.rad2deg(A) - 0.396511) < 1e-5, f"(got {np.rad2deg(A):.6f})")
    _check(results, "D4b wn=125 limit cycle frequency == 44.2478 rad/s "
           "(NOT wn -- 2.8x lower)",
           abs(fq.w_peak - 44.2478) < 1e-3, f"(got {fq.w_peak:.5f})")
    # Threshold is set for this 200 s run: the transient is still draining, so
    # sigma bottoms out near 1e-10 here. The 400 s run in limit_cycle.s5 reaches
    # -1.8e-15 over t = 300-400 s. Either way it is 8+ orders below the +0.009
    # growth rate seen just above the boundary, i.e. periodic.
    _check(results, "D4c wn=125 limit cycle is periodic: |sigma| < 1e-8 over t=150-200 s",
           abs(sg) < 1e-8, f"(sigma {sg:+.2e})")
    ticks = (2 * np.pi / fq.w_peak) / 0.001
    _check(results, "D4d wn=125 orbit period is an integer number of control ticks",
           abs(ticks - round(ticks)) < 1e-3, f"(T/dt_ctrl = {ticks:.4f})")

    # D5: the settled amplitude depends on the initial condition (multiple
    # coexisting orbits) -- this is the finding, so pin it.
    amps = []
    for th0 in (0.002, 1.0):
        hh = _run(125.0, th0, 200.0, dt=0.0001)
        Aa, _, _ = peak_amplitude(hh["t"], hh["theta"], 150.0, 200.0)
        amps.append(float(np.rad2deg(Aa)))
    _check(results, "D5 wn=125: theta0=0.002 and theta0=1 settle on DIFFERENT orbits",
           abs(amps[0] - amps[1]) > 1e-3,
           f"(A = {amps[0]:.6f} vs {amps[1]:.6f} deg, ratio {max(amps)/min(amps):.4f})")

    # D6: above the band there is no settled amplitude; A*w^2 is what converges.
    h = _run(140.0, 1.0, 300.0, dt=0.0001)
    A1, _, _ = peak_amplitude(h["t"], h["theta"], 100.0, 200.0)
    A2, _, _ = peak_amplitude(h["t"], h["theta"], 200.0, 300.0)
    f1 = osc_frequency(h["t"], h["theta"], 100.0, 200.0).w_peak
    f2 = osc_frequency(h["t"], h["theta"], 200.0, 300.0).w_peak
    r1, r2 = A1 * f1 ** 2, A2 * f2 ** 2
    _check(results, "D6a wn=140: amplitude still growing at t=300 s (no settled A)",
           A2 / A1 > 1.3, f"(A {np.rad2deg(A1):.2f} -> {np.rad2deg(A2):.2f} deg)")
    _check(results, "D6b wn=140: A*w^2 converges to ~14.8 rad/s^2 instead",
           abs(r1 - r2) / r2 < 0.02 and abs(r2 - 14.8) < 0.3,
           f"(A*w^2 {r1:.4f} -> {r2:.4f}; alpha_max {k*np.deg2rad(5.0):.4f}, "
           f"(4/pi)*alpha_max {4/np.pi*k*np.deg2rad(5.0):.4f})")

    # D7: delta_max scale invariance (exact while sin(delta) ~ delta).
    A_by_dmax = []
    for dmax in (0.5, 1.0, 2.0):
        hh = _run(125.0, 1.0, 200.0, dt=0.0001, dmax=dmax)
        Aa, _, _ = peak_amplitude(hh["t"], hh["theta"], 150.0, 200.0)
        A_by_dmax.append(float(np.rad2deg(Aa)) / dmax)
    spread = max(A_by_dmax) / min(A_by_dmax) - 1.0
    _check(results, "D7 A/delta_max constant to <5% for small delta_max (P2 scaling)",
           spread < 0.05, f"(A/dmax = {[f'{x:.5f}' for x in A_by_dmax]}, spread {100*spread:.2f}%)")

    ok = all(results)
    print(f"----> {len(results)} checks, {sum(results)} passed, "
          f"{len(results)-sum(results)} failed: "
          f"{'ALL GREEN' if ok else 'RED (failures above)'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
