> [!note] Phase 0.3 close-out — 2026-11-17
> Regenerated at dt = 31.25 µs: conditional AW clamp time 112.0 → 133.5 ms, near-rail time 114.0 → 92.0 ms (same directions). See [phase-0.3-validation](../../phase-0.3-validation.md).

# Clamp Time vs Near Rail Time

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

There are two different questions:

- How long is the controller asking for more than the firmware allows?
- How long is the actual gimbal close to its travel limit?

With clamp → lag, the command can already be clipped while the servo is still moving toward the limit. So those times do not have to increase together.

The September review reproduced these values for θ_0 = 30°, ω_n = 6, Ki = 0.3, +0.2 N·m bias, conditional anti-windup, and a 0.5 ms plant/controller period:

| Metric | No lag | 10.6 ms lag |
|---|---:|---:|
| Firmware-clamp time | 111.5 ms | 133 ms |
| Delivered near-rail time | 114 ms | 91.5 ms |

The controller keeps asking for a large correction longer, while the servo spends less time near the actual rail. No contradiction: they measure different signals.

The metric uses 99% of the rail, but `0.3-windup-lag.png` currently shades an almost-exact-rail threshold. Claude needs to make those agree before regenerating it. The old +11 ms result belonged to the other clamp ordering.

Anti-windup here uses raw versus firmware-clamped command. Using actual servo position would also respond during ordinary lag. That is a different tracking design, not proof that steady-state bias rejection must always be destroyed; at an attainable constant equilibrium, actual and requested position can coincide.

takeaway: name the signal and threshold whenever saying “saturated.”

Connected: [Phase 0.3 No. 10 Clamp Ordering 7.25.26](Phase%200.3%20No.%2010%20Clamp%20Ordering%207.25.26.md) · [Phase 0.3 No. 11 Anti Windup Gating](Phase%200.3%20No.%2011%20Anti%20Windup%20Gating.md) · [Phase 0.3 No. 22 What the Recoverable Envelope Means](Phase%200.3%20No.%2022%20What%20the%20Recoverable%20Envelope%20Means.md)

## Graph-by-graph analysis

[windup-lag](../../analysis/phase-0.3-graphs.md#08-windup-lag).
