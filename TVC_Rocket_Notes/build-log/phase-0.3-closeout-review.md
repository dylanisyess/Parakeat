> **Update:** The Claude handoff described below was cancelled. The follow-up documentation work is recorded at the end of this historical review. Current checklist: [validation](../analysis/phase-0.3-validation.md).

# Phase 0.3 closeout review — 2026-11-17

Scope: review what remains, draft the Obsidian writeups in the style of the existing notes, and prepare a Claude Code prompt to complete the technical work and merge. No simulation code, gains, figures, or Git history were changed in this pass. Main has not been merged or pushed.

## What is already there

The branch is `0.3-servo-lag`; the inspected HEAD is `89bb9bd`. Servo state, clamp ordering, separate controller timing, exact held-input servo update, continuous root analysis, sampled linear analysis, and nonlinear experiments already exist. The actual vault is `TVC_Rocket_Notes/`, not the stale `vault/` path in the supplied context.

Before this pass, the working tree already had a modified `decisions/contribution-path.md` and untracked `2026-09-25-project-review.md` and `phase-0.3-completion-guide.md`. They were read/preserved, not overwritten. Git remote state was not refreshed, so local branch tracking is not proof of current remote contents.

## Documentation completed in this pass

- Drafted learning notes 13–25 plus 26 (convergence) and 27 (gain-design conclusion), following the existing short explanations, equations and takeaways. They are explicitly AI-assisted drafts awaiting Dylan's read-through.
- Added [phase-0.3-index](../learning-log/phase-0.3-index.md) with a reading order and two-way concept links.
- Added dated corrections before original notes 7, 7b, 9, 10, 11 and 12; original text is retained as history.
- Added [phase-0.3-figure-register](phase-0.3-figure-register.md) accounting for all 18 existing figures and their evidence status.
- Added [phase-0.3-claude-prompt](phase-0.3-claude-prompt.md) with specific repairs, validation, evidence and merge steps.
- Updated entry-point status and marked old decision/build-log interpretations as historical where superseded.

## Confirmed checks

`python sim/test_regression.py` passed **26/26** checks with the available Python 3.14 runtime and numpy 2.5.1. This reproduces existing numerical pins; it does not cure the known convergence and measurement defects.

Directly recomputed with the existing code:

| Quantity | Result |
|---|---:|
| Continuous PD boundary, ζ=.7, τ=.0106 | 132.0754717 rad/s |
| τ+h/2 approximation, h=.001 | 126.1261261 rad/s |
| Sampled PD boundary, h=.001 | 116.2915376 rad/s |
| Sampled boundary ringing frequency | 121.1798362 rad/s |
| Nominal continuous PD poles | −85.5396, −4.4000 ± 4.5104j s⁻¹ |
| Nominal continuous PID poles, Ki=.3 | −85.5327, −1.6736, −3.5666 ± 3.8098j s⁻¹ |

The remaining historical overshoot, windup and grid counts are attributed to the September review/existing runs. No exhaustive figure sweep or new convergence study was run here. Existing figures were not newly visually inspected in this pass.

## Remaining before merge

1. Repair “linear” onset clipping, failed-fit classification, and noise-floor handling.
2. Reconcile post-step state timestamps with start-of-interval commands; preserve controller application semantics. Include initial state when checking departure limits.
3. Align near-rail metrics/shading and honest finite-window settling reports. Make effective controller periods explicit.
4. Reproduce core results with tracked metadata, and run focused convergence at fixed gains/controller period. Keep PD theory separate from PID experiments.
5. Regenerate affected core figures or retire historical interpretations, then finalize the README and current decision summary from that evidence.
6. Commit and merge through the available repository workflow, recording actual results and merge identifiers. Unresolved nonlinear classification can remain an explicitly provisional extension.

The default recommendation is to retain the existing wn=6, ζ=.7 comparison baseline pending convergence, not introduce a new gain choice. No. 27 contains explain-back questions before advancing the model.

## Follow-up after the documentation review

All 18 images were visually inspected, and [individual graph analyses](../analysis/phase-0.3-graphs.md) were added with setup, observations, explanation and limits. The README was rewritten around the implemented model and its actual validation status. Added a contribution guide, PR template, dependency list, and draft PR description.

The new `sim/phase03_snapshot.py` reproduces baseline, damping, windup and nominal linear boundaries using existing simulation functions; results are retained under `results/phase-0.3/`. It does not alter the controller/dynamics or run the full envelope/convergence studies. The earlier “not newly visually inspected” statement applies only to the first pass.

The old amplitude-collapse description was corrected: frequency was measured, not inferred from amplitude. The withdrawn substitution changed the interpretation of fixed gains and produced a rescaled acceleration ratio. Existing `limit_cycle.py` merges cached section outputs rather than blindly replacing the whole JSON; partial/stale cached results still lack complete publication provenance.

No Git commits, push, PR creation or merge were performed. A remote-ref query failed with a network resolution error, so current remote state remains unverified.
