"""
Regression harness -- runs the load-bearing Phase 0.2/0.3 assertions with NO
plotting, so a savefig error can never again shadow them (it did: the 0.2
baseline asserts lived after a plot call that crashed on a missing figures/
folder, so on a clean checkout they never executed -- see decisions/servo-lag.md).

Run:  python sim/test_regression.py     (exit 0 = all green, 1 = a failure)
"""

import sys
import dataclasses
import numpy as np

from pitch_1dof import Scenario, simulate, BASELINE_PD_10
from recoverable_envelope import BASE as ENV_BASE, classify


def _check(results, name, ok, detail=""):
    results.append(ok)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}  {detail}")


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
    _check(results, "tau=0: both servo orderings identical", same_all)
    # dt_plant <= tau/10 guard must fire.
    try:
        simulate(Scenario(name="g", tau_servo=0.005, dt=0.001))
        _check(results, "dt<=tau/10 guard raises", False)
    except ValueError:
        _check(results, "dt<=tau/10 guard raises", True)

    ok = all(results)
    print(f"----> {'ALL GREEN' if ok else 'RED (failures above)'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
