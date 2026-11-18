# TVC / Propulsive-Landing Rocket — Project Context

## What this project is
A thrust-vector-controlled (TVC) model rocket. **The control system is the actual
contribution, not the rocket** — the rocket is just the demonstrator. I'm taking the
**open-source path**: build and thoroughly document an open TVC flight-control stack.
BPS.space keeps theirs closed, so a clean, well-documented open version fills a real gap.

- Full build plan: @tvc-rocket-plan.md
- My Obsidian vault (Figures, design notes, decisions, overview) lives in `./vault/`.
  Read relevant notes there for context, and when we make a real decision,
  add or update a note in the vault so the reasoning is captured.

## How I want you to work with me (important — read this every session)
I am not a strong coder and I lean on you to write code. That's fine for boilerplate.
BUT the **control loop, the state estimator, and the rigid-body dynamics** are
(a) my actual research contribution and (b) safety-critical. I need to genuinely own
those ideas, not just possess the code.

So:
- **Vibe-code boilerplate freely** — plotting, file I/O, glue, scaffolding, CLI.
- For anything touching **control, state estimation, or dynamics**: write the code,
  but **explain it as you go** — the equations, the sign conventions, why each term
  exists, and what would break if it were wrong. Do not hand me a black box.
- When you make a modeling choice (integration scheme, filter type, gain-tuning
  method), state why, and check that I follow before building further on top of it.
- Prefer teaching a concept with a small runnable example over a wall of theory.
- If I seem to be accepting control/estimation code without understanding it,
  slow down and walk me through it — that's the whole point of this project.
- Curated figures (anything referenced by README, PRs, or notes) are saved to
  TVC_Rocket_Notes/figures/, named <phase>-<what>.png (e.g. 0.2-envelope.png).
  Throwaway diagnostic plots go to out/ (gitignored). The old repo-root
  figures/ folder is retired.

## Current status
**Phase 0.3 (servo lag + sampled control) validated and closed 2026-11-17.** Next: Phase 0.4.
Done: 1-DOF pitch sim with PID (0.1); ±5° gimbal saturation + anti-windup + recoverable
envelope (0.2); first-order servo lag, 1 kHz ZOH controller, exact sampled-data analysis,
fixed-controller convergence study (0.3). Record: TVC_Rocket_Notes/phase-0.3-validation.md;
handoff: TVC_Rocket_Notes/build-log/phase-0.3-handoff.md.

Next, in order:
1. (0.4) Swap constant thrust for a real motor thrust curve, so control effectiveness varies mid-flight.
2. Sensor noise and bias.
3. Move from PID toward LQR/LQI.
4. Add a state estimator (complementary filter, then Kalman) fusing gyro + accel (+ mag).

Full phase ladder with done-criteria: TVC_Rocket_Notes/Phases.md.

## Conventions & things not to break
- Python, numpy + matplotlib.
- **Sign conventions are load-bearing.** Positive gimbal angle δ is DEFINED as the
  deflection that produces positive pitch torque. On real hardware this mapping must
  be physically verified — a reversed servo turns negative feedback into divergence,
  not oscillation. Flag it whenever sign matters.
- Use **semi-implicit Euler** for the sim integrator (update rate, then angle) — more
  stable than naive Euler for oscillatory systems.
- Derivative feedback comes from the **measured rate** (gyro / ω), never from
  differentiating the noisy angle estimate.
- The control system is safety-critical. When unsure whether to explain, explain more.

## Simulation-evidence rules (from the Phase 0.3 validation — do not regress)
Full record: TVC_Rocket_Notes/phase-0.3-validation.md.
- **Metrics and fits are read at controller sample instants** (`pitch_1dof.controller_samples`),
  initial state included, and are **target-relative** (e = θ − θ_ref). Overshoot is a fraction
  of |e0| (step size, or initial offset for zero-target runs); settling is timed from the
  step/disturbance time; "not settled within the run" is `None`, never a fabricated time.
- **Controller period is always explicit** in analysis runs (never `dt_ctrl=0`). The plant dt
  must divide it exactly (`simulate()` raises otherwise). Phase 0.3+ analysis uses
  `PRODUCTION_DT = Tc/32 = 31.25 µs` (chosen by `sim/phase03_convergence.py`).
- **Coarse plant steps are optimistic.** Semi-implicit Euler with a 1 kHz ZOH controller pushes the
  sim's stability boundary up by ≈ +15 %·(dt/1 ms) (+19 % at dt = 1 ms, +0.48 % at 31.25 µs).
  Any near-boundary number (boundary location, growth rate within a few % of it) must be
  Richardson-extrapolated (dt, dt/2) or taken from the exact sampled model — the raw growth rate
  1 % from the boundary is still ~50 % off at production dt.
- **Every fit has a status.** `INDETERMINATE` (failed / ill-conditioned / NaN) is never a stability
  verdict; use `lc_tools.growth_class` — only `DECAYING` counts as stable. Never map a failed fit
  to −inf, 0, or "decayed".
- **One source for actuator limits:** `GIMBAL_LIMIT_DEG`, `RAIL_FRACTION`; clamp activity comes from
  the logged exact flag `h["clamp_active"]`. Any test or experiment called "linear"/"unclipped"
  asserts `clamp_tick_count(h) == 0`.
- **Tests:** keep regression pins `[R]` (golden values) separate from validation checks `[V]`
  (independent prediction). A test name may not claim more than its assertion.
- **Nonlinear-orbit claims** (limit cycles, distinct orbits, mode locking) are PROVISIONAL until
  shown with full-state recurrence, attraction and fixed-controller plant-step convergence
  (TVC_Rocket_Notes/decisions/limit-cycles.md).
- The notes vault is `./TVC_Rocket_Notes/` (the `./vault/` path above is stale).
