# TVC Rocket — Project Overview & Context

> **Read this first.** Single entry point for the project. New chat given this vault: start here, then read linked notes as needed.

## What the project is
Build a **thrust-vector-controlled (TVC) model rocket** — finless, stays upright by gimbaling its motor's thrust (the SpaceX principle). Propulsive upright landing is a stretch goal, not the success criterion. **The control system is the actual project; the rocket is just the demonstrator.**

## Core strategy (don't skip to rockets)
Prove the control system on safe, reusable, throttleable hardware first, then graduate:
**simulate → EDF test stand → EDF hopper → solid-motor flight.**
Each stage is a real, showable result that de-risks the next. See [Phases](Phases.md) for the public roadmap.

## Decisions made (committed)
1. **Contribution path: OPEN-SOURCE** — build/document an open TVC flight-control stack (BPS's is closed). Benchmark comparison can be layered on later. See decisions/contribution-path.md.
2. **Coding: AI-assisted, but I own the control system** — vibe-code boilerplate freely, but genuinely understand the control loop, state estimator, and dynamics. AI writes code AND explains the control/estimation/dynamics as it goes. See decisions/coding-approach.md.

## Current status

Phase 0 — simulation and control design. Phases 0.1 and 0.2 are implemented; Phase 0.3 servo-lag work exists on `0.3-servo-lag` and is being closed out. Nothing in this review establishes hardware readiness.

**Current Phase 0.3 entry point:** [phase-0.3-index](learning-log/phase-0.3-index.md). It links the existing concepts, new AI-assisted learning drafts, figure register, remaining evidence repairs and Claude Code handoff. [phase-0.3-closeout-review](build-log/phase-0.3-closeout-review.md) records the 2026-11-17 checks (26/26 existing regressions passed). Main has not yet received this closeout.

Public phase criteria: [Phases](Phases.md). Simulation source is in `sim/`; the Obsidian vault is `TVC_Rocket_Notes/`. The private plan, when present, is at `private/plan/build-plan.md` inside this vault and is not part of the public handoff.

## Phase ladder
1. Controller stabilizes in simulation ← *current stage: Phase 0.3 closeout*
2. Attitude held on EDF test stand
3. EDF hopper self-stabilizes & lands upright
4. Solid-motor flight, TVC-stabilized ascent (headline)
5. Propulsive landing (moonshot)

## Builder context
SoCal (club: ROC, Lucerne Dry Lake). leans on AI but wants to understand the control theory. FTC control-systems-lead + aerospace background. Motivated partly by applications (open-source GitHub traction + public build-log matter). Strong at content creation → documenting the build is both ISEF material and traction.

## Safety / reality reminders
Only control the boost phase; finless rocket unstable after burnout → parachute recovery. Genuinely tricky control (underactuated, non-minimum-phase) → that's why sim comes first. Plant changes mid-flight (mass/CG/thrust shift). Rocketry = club + NAR/Tripoli safety code + parent for motors, classes E–G, never in a park. Understanding the controller is a safety requirement, not just résumé.

## Vault map

- [Phases](Phases.md) — public phase ladder and completion criteria.
- [phase-0.3-index](learning-log/phase-0.3-index.md) — current learning sequence and closeout status.
- [phase-0-sim](build-log/phase-0-sim.md) — historical build log, with dated corrections.
- [servo-lag](decisions/servo-lag.md) and [anti-windup](decisions/anti-windup.md) — model decisions and their scope.
- [contribution-path](decisions/contribution-path.md) and [coding-approach](decisions/coding-approach.md) — contribution and learning approach.

Learning notes and explanations are part of the public contribution. Material under `private/` remains private.
