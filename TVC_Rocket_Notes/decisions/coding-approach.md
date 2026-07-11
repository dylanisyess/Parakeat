# Coding Approach — DECIDED

**Decision: Use AI coding tools (Claude Code / Codex) heavily, but genuinely own the control system.**

I'm not a strong coder, and that's fine — coding fluency and control-systems understanding are two different skills, and only the second one is my actual contribution.

## The split
- **Vibe-code freely (don't need to understand every line):** logging, plotting, file I/O, serial glue, boilerplate, sim scaffolding.
- **Must genuinely understand:** the control loop, the state estimator, the dynamics model. These are the contribution *and* the safety-critical parts (this thing flies near people).

## How
- Let AI write the code, but don't accept control/estimation/dynamics code I can't read.
- Ask *why* an approach was chosen. Ask it to explain the math and comment it. Rewrite until I could re-derive it myself.
- When stuck, get taught the concept — not just handed the answer.

## Why this matters
- A GitHub repo I can't explain in an interview becomes evidence *against* me.
- A control loop I don't understand is a safety problem, not just a résumé problem.
- The honest "I learned it piece by piece and documented it" story (à la Joe Barnard) is a *stronger* narrative than a suspiciously clean repo.
