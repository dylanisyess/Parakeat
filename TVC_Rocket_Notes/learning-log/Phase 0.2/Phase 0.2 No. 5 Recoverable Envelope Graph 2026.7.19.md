
Explanation of
[[0.2_recoverable_envelope.png]]

Initial pitch rate: positive is rotating away away vertical, negative is rotating back to vertical

This helps us explain the asymmetry between the top right corner and bottom right corner. At an initial pitch angle from 30 degrees to 45 degrees, if the initial pitch rate is negative, the rocket can recover. But if the initial pitch rate is positive, the rocket cannot recover as easily because it has momentum moving away from vertical. The rocket has a fixed maximum angular acceleration, which is when the gimbal is fully saturated  ([[Phase 0.2 No. 3 failures accounted for 2026.7.12]]). Near the boundary, recovery requires the gimbal pinned at its limit, so the edge is set by α_max. This means that the rocket cannot recover if it has enough positive initial pitch rate and initial pitch angle because it does not have the angular acceleration to adjust (cannot brake in time). The diagonal edge shows that it is a combination of the initial pitch angle and pitch rate that decides if the rocket is recoverable

If this was confusing, think of a car driving towards a cliff. The distance from the cliff would be the initial pitch angle, and the speed it is going at would be the initial pitch rate. The car has fixed brakes, so if it is going at a high enough speed towards the cliff (positive pitch rate) and a small distance away from the cliff, is will be unrecoverable. However, if it is the same small distance away but not moving or moving in reverse (pitch rate <= 0), it will be recoverable as it is not driving towards the cliff.

Pr writeup section:
### Recoverable envelope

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