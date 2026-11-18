# Contributing to Parakeat

Parakeat develops an explainable TVC control stack through small, reproducible simulation experiments. A useful change makes both the implementation and its limits easier to understand.

## Model changes

Read [the model decisions](TVC_Rocket_Notes/decisions/servo-lag.md) and [validation status](TVC_Rocket_Notes/analysis/phase-0.3-validation.md). Preserve positive gimbal = positive pitch torque, measured-rate derivative feedback, and the semi-implicit rate-then-angle update unless an explicitly reviewed modeling change replaces them.

Explain equations, units, states, signs and assumptions for control, estimation or dynamics changes. State the prediction before evaluating results. Separate numerical accuracy from physical actuator and controller timing.

## Evidence and documentation

- Run `python sim/test_regression.py` for simulation changes, plus focused checks for changed behavior. Do not relax assertions merely to make failures disappear.
- Record actual parameters, both time steps, initial states, time windows, metric definitions and source revision for quantitative claims.
- Keep curated plots in `TVC_Rocket_Notes/figures/` with phase-prefixed names. Reproducible summaries belong in `TVC_Rocket_Notes/results/`; scratch output belongs in ignored `out/`.
- Use standard relative Markdown links and image embeds for shared docs. Preserve dated learning history, but identify superseded conclusions before readers encounter them.
- Keep private notes, editor state, credentials and dependency installations out of commits.

## Commits and pull requests

Use a focused subject such as `docs: analyze phase 0.3 figures`, `fix: preserve unknown onset fits`, or `test: verify onset convergence at fixed controller period`.

A PR should explain the problem, resulting behavior, validation performed and remaining limitations. Mark incomplete work as draft; passing regressions alone does not close a scientific validation gap. Do not mark a phase complete until its documented criteria are met.

Disclose AI assistance. Generated code, equations and claims require review; learning drafts should not be represented as independently demonstrated understanding.
