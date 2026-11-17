"""Reproduce the small Phase 0.3 documentation snapshot without changing the model.

Run from any directory: python sim/phase03_snapshot.py
This checks existing baseline/windup scenarios and linear analysis, not the full
envelope grids or nonlinear convergence. No figures are overwritten.
"""
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path
import json
import platform
import subprocess

import numpy as np
from pitch_1dof import Scenario, simulate, metrics, k, I, L, T
from lc_tools import sampled_boundary
from servo_lag import prony_zeta


def main():
    root = Path(__file__).resolve().parents[1]
    output = root / 'TVC_Rocket_Notes' / 'results' / 'phase-0.3' / 'documentation-snapshot.json'
    output.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    for name, theta0, ki, bias, aw, duration in (
        ('baseline', 10, 0, 0, 'none', 3),
        ('windup-conditional', 30, .3, .2, 'conditional', 5),
        ('windup-none', 30, .3, .2, 'none', 5),
    ):
        for tau in (0, .0106):
            scn = Scenario(name=name, theta0_deg=theta0, wn=6, zeta=.7,
                           Ki=ki, bias_torque=bias, antiwindup=aw, t_end=duration,
                           dt=.0005, dt_ctrl=.0005, tau_servo=tau)
            h = simulate(scn)
            rows.append({'scenario': asdict(scn), 'metrics': metrics(scn, h)})
    damping = []
    for zeta in (.5, .7, .9):
        row = {'design_zeta': zeta}
        for tau, label in ((0, 'no_lag'), (.0106, 'lag')):
            scn = Scenario(name='damping', theta0_deg=2, wn=6, zeta=zeta,
                           dt=.0005, dt_ctrl=.0005, tau_servo=tau, t_end=6)
            h = simulate(scn)
            row[label] = {'scenario': asdict(scn),
                          'prony_zeta': float(prony_zeta(h['t'], np.rad2deg(h['theta']), order=2 if tau == 0 else 3)),
                          'max_raw_command_deg': float(np.rad2deg(abs(h['delta_cmd'])).max())}
        damping.append(row)
    critical, frequency = sampled_boundary(.7, .001, .0106, k)
    result = {
        'generated_at_utc': datetime.now(timezone.utc).isoformat(),
        'source_revision': subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=root, text=True).strip(),
        'working_tree_has_changes': bool(subprocess.check_output(['git','status','--porcelain'],cwd=root,text=True)),
        'command': 'python sim/phase03_snapshot.py',
        'python': platform.python_version(), 'numpy': np.__version__,
        'physical_parameters': {'I_kg_m2': I, 'L_m': L, 'T_N': T, 'k_per_s2': k},
        'scope': 'Existing numerical model; no new convergence or envelope sweep. Not hardware validation.',
        'metric_caveats': [
            'Existing history labels post-step states with interval-start time; durations are sample counts times dt.',
            'near-rail means abs(delta_act) >= 0.99 * gimbal_limit; firmware clipping is distinct.',
            't_settle is the existing last-outside-sample label for the 0.5 degree band; inspect settled too.',
            'Prony order=2 without lag, 3 with lag, skip_s=0.05; both use h=dt=0.0005, theta0=2 degrees, 6 s duration.',
        ],
        'linear_pd': {'zeta': .7, 'tau_s': .0106, 'controller_period_s': .001,
                      'continuous_boundary_rad_s': 1.4/.0106,
                      'effective_delay_approximation_rad_s': 1.4/.0111,
                      'sampled_boundary_rad_s': critical, 'critical_ringing_rad_s': frequency},
        'runs': rows, 'damping': damping,
    }
    def scalar(value):
        if isinstance(value, np.generic):
            return value.item()
        raise TypeError(type(value).__name__)
    output.write_text(json.dumps(result, indent=2, default=scalar, allow_nan=False)+'\n', encoding='utf-8')
    print(f'Saved {output.relative_to(root)}')
    for row in rows:
        print(row['scenario']['name'], row['scenario']['tau_servo'], row['metrics'])


if __name__ == '__main__':
    main()
