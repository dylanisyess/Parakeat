
[[0.2-windup.png.png]]
[[0.2-windup-severe.png.png]]

# Reading the windup figures (Phase 0.2)
*(assembled 2026-07-19 from my failure-mode notes + chat exchanges)*

## What the three panels are
1. **θ vs t** — the outcome. Did it settle, where, how much overshoot.
2. **δ_cmd vs δ_act** — the effort. The gap between them IS saturation
   made visible; while the gap is open, the spliced equation describes
   nothing (see: assumption sentence note).
3. **Integrator vs t** — the memory (the bucket). This panel is the *why*
   behind panel 1's *what*.

## The bucket, replayed on the severe graph
- While pinned at ±5°, the error stays large and same-signed → the bucket
  fills the whole time (`integral += e·dt`) → but the output is already
  clipped, so the extra water buys nothing.
- When the rocket finally recovers, the flooded bucket must DRAIN before
  the command comes off the rail — and draining only happens while the
  error is opposite-signed, i.e. **while the rocket is overshooting**.
  The overshoot isn't a side effect of the flooded bucket; it's the
  draining mechanism itself.
- Severe graph: bucket floods during the long 60° saturation → 18.9°
  overshoot, 3.0 s settling. Mild graph: pinned only ~150 ms at 30° →
  bucket barely overfills → 2.41° overshoot.

## My finding
**Windup severity scales with time-in-saturation, not depth.**
Asking for 12° when the limit is 5° for a moment is harmless;
asking for 6° for two seconds is not.

## The fix (and why it can't break bias-canceling)
Conditional integration: freeze the bucket only when (a) output saturated
AND (b) integrating would push deeper. Prevention during, not cleanup
after; freeze, not reset. It can't interfere with the bucket's day job —
holding the ~2.5° standing offset that cancels bias torque — because that
job happens entirely in the unsaturated regime where condition (a) is
false. The two mechanisms live in disjoint regimes.

## Why gentler gains don't fix windup
Gentler gains lower *commanded* gimbal — but a big disturbance saturates
anyway, and slower recovery dynamics mean MORE time pinned, which is the
thing severity actually scales with.

## What to watch for next (predictions to check in 0.3/0.4)
- Servo lag and thrust decay extend saturation windows at ordinary
  attitudes → windup should start biting at recoverable tilts, not just
  near-doomed ones.
- Re-run of the envelope sweep with servo lag should pull the bang-bang
  boundary inward.