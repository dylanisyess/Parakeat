## Change

Adds first-order servo dynamics and sampled-control analysis to Parakeat's single-axis TVC simulation. The gimbal follows a firmware-limited command instead of moving instantly; a zero-lag configuration preserves the earlier reference behavior.

Documents how vehicle parameters produce PD gains, how servo lag changes the modes, and why continuous and sampled stability boundaries differ. Adds analyses of all 18 curated Phase 0.3 figures, connected learning notes, a reproducible numerical snapshot, and a revised project README.

## Validation

- Existing regression harness: 26/26 checks passed on 2026-11-17.
- Baseline, Prony damping and windup comparisons rerun using `sim/phase03_snapshot.py`; configurations and results retained under `TVC_Rocket_Notes/results/phase-0.3/`.
- Nominal PD boundaries reproduced: continuous 132.0755 rad/s; sampled at 1 kHz 116.2915 rad/s.
- All 18 existing figures visually reviewed against their generators. Full envelope and nonlinear sweeps were not rerun in this documentation pass.

## Remaining before Phase 0.3 completion

This is a draft while core validation remains: repair clipped linear-onset inputs and invalid-fit classification, reconcile state/command timestamps and metric labels, and run focused fixed-controller convergence with retained sweep results. Nonlinear orbit findings remain provisional. The detailed checklist is in `TVC_Rocket_Notes/analysis/phase-0.3-validation.md`.

The project remains a constant-thrust, single-axis simulation. This PR does not establish flight or hardware readiness.

## AI assistance

AI tools assisted implementation, review and documentation drafting. Learning notes are marked as drafts for the author's review and explain-back. Numeric evidence is distinguished from interpretation, and superseded claims are retained with corrections.
