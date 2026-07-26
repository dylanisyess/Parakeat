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
**Phase 0 — simulation & control design.**
Done: minimal 1-DOF pitch simulation with a PID controller that recovers from an
initial disturbance (`tvc_pitch_sim.py`). Verified: P-only oscillates, PD settles,
I-term cancels a constant bias torque.

Next, in order:
1. Enforce the ±5° gimbal saturation and observe what it does to aggressive gains.
2. Add servo lag (first-order, ~15 Hz bandwidth) — the gimbal can't move instantly.
3. Swap constant thrust for a real motor thrust curve, so control effectiveness varies mid-flight.
4. Move from PID toward LQR/LQI.
5. Add a state estimator (complementary filter, then Kalman) fusing gyro + accel (+ mag).

Full phase ladder with done-criteria: TVC_Rocket_Notes/phases.md.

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
