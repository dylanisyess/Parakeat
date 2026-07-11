# TVC Rocket — Project Overview & Context

> **Read this first.** Single entry point for the project. New chat given this vault: start here, then read linked notes as needed.

## What the project is
Build a **thrust-vector-controlled (TVC) model rocket** — finless, stays upright by gimbaling its motor's thrust (the SpaceX principle). Propulsive upright landing is a stretch goal, not the success criterion. **The control system is the actual project; the rocket is just the demonstrator.**

## Core strategy (don't skip to rockets)
Prove the control system on safe, reusable, throttleable hardware first, then graduate:
**simulate → EDF test stand → EDF hopper → solid-motor flight.**
Each stage is a real, showable result that de-risks the next. See plan/build-plan.md for full detail.

## Decisions made (committed)
1. **Contribution path: OPEN-SOURCE** — build/document an open TVC flight-control stack (BPS's is closed). Benchmark comparison can be layered on later. See decisions/contribution-path.md.
2. **Coding: AI-assisted, but I own the control system** — vibe-code boilerplate freely, but genuinely understand the control loop, state estimator, and dynamics. AI writes code AND explains the control/estimation/dynamics as it goes. See decisions/coding-approach.md.

## Current status
Phase 0 (simulation & control design), **just starting — nothing built, no hardware, no repo.**
Next step: minimal single-axis (pitch) sim with a plain PID holding a commanded angle, plotting recovery from a disturbance. Smallest sim first, realism later.

## Phase ladder
1. Controller stabilizes in simulation ← *here, at the start*
2. Attitude held on EDF test stand
3. EDF hopper self-stabilizes & lands upright
4. Solid-motor flight, TVC-stabilized ascent (headline)
5. Propulsive landing (moonshot)

## Builder context
SoCal (club: ROC, Lucerne Dry Lake). leans on AI but wants to understand the control theory. FTC control-systems-lead + aerospace background. Motivated partly by applications (open-source GitHub traction + public build-log matter). Strong at content creation → documenting the build is both ISEF material and traction.

## Safety / reality reminders
Only control the boost phase; finless rocket unstable after burnout → parachute recovery. Genuinely tricky control (underactuated, non-minimum-phase) → that's why sim comes first. Plant changes mid-flight (mass/CG/thrust shift). Rocketry = club + NAR/Tripoli safety code + parent for motors, classes E–G, never in a park. Understanding the controller is a safety requirement, not just résumé.

## Vault map
project-overview.md (here) · plan/build-plan.md · decisions/contribution-path.md · decisions/coding-approach.md · learning-log/control-theory.md · build-log/phase-0-sim.md · todo.md
This vault = private thinking. GitHub repo = public contribution.