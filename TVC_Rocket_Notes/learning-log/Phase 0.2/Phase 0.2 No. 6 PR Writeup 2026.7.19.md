
## What this adds

±5° gimbal clamp with separate command/actual logging, conditional
anti-windup (back-calculation also implemented), scenario system with
regression assertions, and the recoverable-envelope sweep.

## The two failure modes this phase was about
[[Phase 0.2 No. 3 failures accounted for 2026.7.12]]

1. Saturation: the gimbal clips at ±5° while the controller demands more. The gains were derived by substituting the controller into the plant — a step that assumes δ_act = δ_cmd — so during a clip, all closed-loop predictions (settling, overshoot, damping) are void. Mitigation: gains chosen so ordinary disturbances stay under the limit (see gain budget)."
2. Windup: while saturated, the error persists, so the integrator accumulates uselessly — the longer the pin, the bigger the debt, repaid as overshoot during recovery (+18.9° at θ₀=60°). Fix: conditional freeze during saturation (+2.1°)."
## Key numbers
- θ₀=60° windup demo: overshoot +18.9° → +2.1° with anti-windup
- Windup severity scales with time saturated, not depth (30° vs 60° comparison)
- Envelope boundary matches bang-bang stopping limit ω₀=√(2α_max(45°−θ₀))
  within ~4°/s — saturation makes PID time-optimal in the large-error regime
### Integrator windup: mild vs severe
[[0.2-windup.png.png]]
[[0.2-windup-severe.png.png]]

Both figures show the same three panels: pitch angle θ (outcome), commanded
vs actual gimbal (the gap = saturation), and the integrator state (the
mechanism). Read top to bottom: *what happened → when the actuator was
pinned → why*.

**`0.2-windup.png` — θ₀ = 30°, 0.2 N·m bias, PID, no anti-windup.**
The actuator is only pinned for ~150 ms, so the integrator barely
over-accumulates: overshoot is −2.41° (and −1.42° of that occurs even with
the clamp removed — pure integral transient). Windup is real here but minor.

**`0.2-windup-severe.png` — θ₀ = 60°, same setup.**
Extended saturation. While pinned, the error can't shrink, so the integrator
accumulates uselessly (visible in panel 3, ballooning to ~7° equivalent) —
then must drain after recovery, dragging the vehicle to 18.9° of overshoot
and 3.0 s settling. With conditional anti-windup (freeze accumulation while
saturated *and* integrating would deepen it): 2.1° overshoot, 1.4 s settling.

**The finding the pair demonstrates:** windup severity scales with *time
spent saturated*, not with how far past the limit the command goes. 30°
barely winds up; 60° is dominated by it. This is why anti-windup matters
even though mild-disturbance runs look fine without it — and why it will
matter more once servo lag (0.3) and a decaying thrust curve (0.4) extend
saturation windows at ordinary attitudes.

### Recoverable envelope
[[0.2_recoverable_envelope.png]]

**`0.2-envelope.png`** — sweep of initial conditions (θ₀: 0–60°, ω₀: −150
to +150 °/s, 3,721 runs of the existing `simulate()`) classified RECOVERED
if the vehicle returns to |θ| < 2° within the 2.5 s burn window without
ever exceeding 45°. 70% of the grid recovers. The controller under test is
the full Phase 0.2 stack: PID, ±5° clamp, conditional anti-windup.

**What the map shows.** Fate is decided by the *pair* (θ₀, ω₀), not by
tilt alone: at θ₀ = 40°, the vehicle recovers easily if rotating back
toward vertical (ω₀ < 0) and is unrecoverable if rotating away fast
enough — same angle, opposite outcomes. The asymmetry in ω₀ follows
directly: the failure boundary at +45° only threatens rotation *toward*
it.

**The boundary is physics, not tuning.** Max angular acceleration with
the gimbal pinned is α_max = k·sin 5° ≈ 689 °/s². Bang-bang stopping
distance from rate ω₀ is ω₀²/(2α_max), so failure requires
θ₀ + ω₀²/(2α_max) > 45°, giving the predicted edge
ω₀ = √(2α_max(45° − θ₀)) — overlaid dashed on the figure, matching the
empirical boundary within ~4 °/s. A plain PID tracks the time-optimal
limit because saturation makes it bang-bang automatically in the
large-error regime: the command rails, the clamp delivers max authority,
and anti-windup lets it come off the rail cleanly.

**Caveats (what this figure does NOT claim):**
- The vertical wall at θ₀ = 45° is definitional — those starts violate
  the departure criterion at t=0; the dynamics never got a vote.
- No failures on the ω₀ < 0 side *within the swept range*; extrapolation
  suggests they'd begin near −250 °/s, untested.
- The 2.5 s burn constraint never binds — the 45° limit always fails
  first under these criteria.
- No aerodynamics in the model yet, so this envelope is optimistic. A
  real finless vehicle has a destabilizing torque that grows with angle.
  Expected to shrink further with servo lag (0.3) — re-running this
  sweep per phase will quantify each imperfection's cost in envelope
  area.
