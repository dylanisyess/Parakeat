# Growing Oscillations

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

If oscillations keep getting larger, that is not a settled limit cycle just because the trace looks repetitive.

The lower-right panel of `0.3-lc-traces.png` follows the ω_n = 140 case. The regression checks compare amplitude in 100–200 s and 200–300 s windows and require growth between them. Those are deliberately long diagnostic runs, not a rocket's burn duration.

For a nearly sinusoidal angle, angular acceleration amplitude is Aω². An amplitude that rises while frequency falls can leave Aω² roughly constant. That explains why bounded torque does not imply bounded angle: torque limits acceleration, not how far angle can accumulate.

`0.3-amp-vs-omega.png` needs to distinguish growing runs from settled ones. Otherwise an amplitude measured from one arbitrary window looks like an equilibrium amplitude when it isn't.

Calling this an exact “tumbling boundary” would go too far. The model is one rotational axis with constant thrust and no translation or aerodynamics. It shows growth in that model and time window, not a complete flight outcome.

takeaway: report “still growing at the end of this run,” including the time window and plant step. Do not replace a finite observation with “never settles.”

Connected: [Phase 0.3 No. 12 Limit Cycles](Phase%200.3%20No.%2012%20Limit%20Cycles.md) · [Phase 0.3 No. 13 Describing Functions and Amplitude](Phase%200.3%20No.%2013%20Describing%20Functions%20and%20Amplitude.md) · [Phase 0.3 No. 23 Sampling and Candidate Mode Locking](Phase%200.3%20No.%2023%20Sampling%20and%20Candidate%20Mode%20Locking.md)

## Graph-by-graph analysis

[lc-traces](../../analysis/phase-0.3-graphs.md#12-lc-traces), [amp-vs-omega](../../analysis/phase-0.3-graphs.md#14-amp-vs-omega).
