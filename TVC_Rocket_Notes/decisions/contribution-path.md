# Contribution Path — DECIDED

**Decision: Open-source contribution path.** Build and thoroughly document an *open* TVC flight-control stack (hardware + software). Not the benchmark/controller-comparison path.

## Why
- Open code can be read, rerun and checked by anyone, which is the point of a project about understandable, reproducible gain design.
- BPS.space keeps their flight software closed, so a clean, documented, *open* version fills a genuine gap.
- Other builders can reuse the gain derivation and the simulation checks instead of starting from guessed gains.
- Benchmark testing (LQR vs. nonlinear/adaptive, quantified comparison) can be added *later* on top of this same stack. Not either/or forever — just not the starting focus.

## What this means for how I work
- The **control system is the science** — the rocket is just the demonstrator.
- Priority is a clean, readable, reproducible codebase + good docs (README, wiring, "how the control loop works"), not a novel measured result (yet).
- Only strictly need *one* controller that works well — but everything around it has to be polished.

## Reminder to self
The public-facing docs belong in the **GitHub repo**, not buried in this vault. This vault = private draft/thinking. Repo = the actual contribution.

## Clarification from Dylan — 2026-09-25: derived gains are a core feature

Parakeat is intended to give users **gains derived from their vehicle model and desired response**, rather than leave them to guess controller gains. The contribution includes the understandable path from physical parameters to controller settings, with simulation checks against actuator and timing constraints.

The current simulator already derives Kp and Kd from `k = T*L/I`, desired natural frequency, and damping ratio. Ki is still a supplied parameter; the complete user-facing, constrained gain-design workflow remains a goal. Derived gains depend on model accuracy and feasible response targets, so validation and measurement remain part of the workflow.

Comparison checked on 2026-09-25: [TVC-Rocket-Flight-Code's Rocket.h](https://github.com/tomkuttler/TVC-Rocket-Flight-Code/blob/main/TVC-Flight-Code/Rocket.h) supplies fixed PID values (0.6, 0.05, 0.125) and states they were tuned in Simulink and verified with AeroVECTOR. Its published PID implementation accepts supplied gains. The inspected repository does not expose an equivalent vehicle-parameter-to-gain derivation workflow. This does not establish that its author guessed the gains or that no other project offers model-based gain design.

The comparison narrows the 2026-09-25 review: existing open flight code does not by itself duplicate Parakeat's intended gain-design and teaching contribution. Pole placement itself is established mathematics; the intended value is making it accessible, reproducible, and validated for the user's model.
