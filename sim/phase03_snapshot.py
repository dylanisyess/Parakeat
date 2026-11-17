"""Reproduce every Phase 0.3 headline comparison with the validated tooling and
save each experiment's configuration NEXT TO its results.

Run from any directory:  python sim/phase03_snapshot.py     (~25 min on 8 cores)

What it runs (all in sim/servo_lag.py / servo_analysis.py, nothing duplicated):
  * zeta sweep (Prony on controller samples)            -> 0.3-zeta-sweep.png
  * wn = 6 baseline lag vs no-lag                         -> 0.3-baseline-lag.png
  * wn sweep (overshoot, settling, growth class)          -> 0.3-wn-sweep.png
  * linear onset vs controller period (the "2.7x" result)  [table only]
  * apparent finite-window onset                          -> 0.3-onset-window.png
  * windup with/without lag                               -> 0.3-windup-lag.png
  * recoverable envelopes wn = 6 and wn = 40              -> 0.3-envelope-*.png
  * continuous-root analysis figures                      -> 0.3-zeta-eff-formulas.png,
                                                             0.3-wncrit-vs-invtau.png
Every run uses the production plant step (pitch_1dof.PRODUCTION_DT = 31.25 us,
chosen by sim/phase03_convergence.py) with an explicitly stated controller
period. No seeds: the simulation is deterministic.

Output: TVC_Rocket_Notes/results/phase-0.3/documentation-snapshot.json
"""
from datetime import datetime, timezone
from multiprocessing import Pool
from pathlib import Path
import json
import platform
import subprocess
import time

import numpy as np

import servo_lag as SL
import servo_analysis as SA
from pitch_1dof import k, I, L, T, PRODUCTION_DT, METRIC_CONVENTION, GIMBAL_LIMIT_DEG, RAIL_FRACTION
from lc_tools import sampled_boundary


def _git(root, *args):
    return subprocess.check_output(["git", *args], cwd=root, text=True).strip()


def main():
    root = Path(__file__).resolve().parents[1]
    output = root / "TVC_Rocket_Notes" / "results" / "phase-0.3" / "documentation-snapshot.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    SL.FIG_DIR.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    res = {}
    with Pool() as pool:
        res["zeta_sweep"] = SL.task_zeta()
        res["baseline"] = SL.task1_baseline()
        res["wn_sweep"] = SL.task2_wn_sweep(pool)
        res["onset_vs_controller_period"] = SL.task_onset_linear(pool)
        res["onset_window"] = SL.task_onset_window(pool)
        res["windup"] = SL.task3_windup()
        res["envelope"] = SL.task4_envelope(pool)
    SA.plot_zeta_eff_formulas()
    SA.plot_wncrit_vs_invtau()

    crit, ring = sampled_boundary(.7, .001, .0106, k)
    rev = _git(root, "rev-parse", "HEAD")
    dirty_sim = bool(_git(root, "status", "--porcelain", "--", "sim"))
    snapshot = {
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "source_revision": rev,
        "sim_dir_modified_vs_revision": dirty_sim,
        "command": "python sim/phase03_snapshot.py",
        "runtime_s": round(time.time() - t0, 1),
        "python": platform.python_version(), "numpy": np.__version__,
        "seeds": "none (deterministic simulation)",
        "physical_parameters": {"I_kg_m2": I, "L_m": L, "T_N": T, "k_per_s2": k,
                                "gimbal_limit_deg": GIMBAL_LIMIT_DEG, "rail_fraction": RAIL_FRACTION},
        "numerics": {"plant_dt_s": PRODUCTION_DT,
                     "plant_dt_source": "TVC_Rocket_Notes/results/phase-0.3/convergence.json",
                     "integrator": "semi-implicit Euler (omega then theta), exact servo step"},
        "metric_convention": METRIC_CONVENTION,
        "scope": "Ideal single-axis model, constant thrust. Not hardware validation.",
        "linear_pd": {"zeta": .7, "tau_s": .0106, "controller_period_s": .001,
                      "continuous_boundary_rad_s": 1.4 / .0106,
                      "effective_delay_approximation_rad_s": 1.4 / .0111,
                      "sampled_boundary_rad_s": crit, "critical_ringing_rad_s": ring},
        "experiments": res,
    }

    def scalar(value):
        if isinstance(value, np.generic):
            return value.item()
        if isinstance(value, np.ndarray):
            return value.tolist()
        raise TypeError(type(value).__name__)

    def nan_to_none(o):
        if isinstance(o, float) and not np.isfinite(o):
            return None
        if isinstance(o, dict):
            return {kk: nan_to_none(v) for kk, v in o.items()}
        if isinstance(o, (list, tuple)):
            return [nan_to_none(v) for v in o]
        return o

    text = json.dumps(nan_to_none(json.loads(json.dumps(snapshot, default=scalar))),
                      indent=1, allow_nan=False)
    output.write_text(text + "\n", encoding="utf-8")
    print(f"Saved {output.relative_to(root)}  (revision {rev[:8]}, sim modified: {dirty_sim}, "
          f"{snapshot['runtime_s']:.0f} s)")


if __name__ == "__main__":
    main()
