> [!note] Phase 0.3 close-out — 2026-11-17
> The envelope grids were re-run at dt = 31.25 µs with h = 1 ms held fixed; current counts are in the validation record. See [phase-0.3-validation](../../phase-0.3-validation.md).

# What the Recoverable Envelope Means

> AI-assisted draft, 2026-11-17. Written to match the short explanations in my existing notes; still needs my own read-through and explain-back. Historical graph numbers are labelled separately from checks rerun today.

The envelope is the set of tested initial conditions that this controller recovered from under a particular definition. It is not every state from which any controller could recover.

The existing sweep uses a 61×61 grid: θ_0 from 0° to 60°, and ω_0 from −150°/s to +150°/s. Recovery means staying within 2° over the final 0.3 s of a 3 s run, recovering by 2.5 s, and never exceeding the 45° departure limit in the recorded states. The initial state also needs checking explicitly when the logging is repaired. Initial servo and integrator states also belong to the test definition.

Historical counts from the existing analyses:

| Design ω_n | No lag | With lag | Relative count loss |
|---|---:|---:|---:|
| 6 rad/s | 2617 | 2598 | about 0.7% |
| 40 rad/s | 2617 | 2330 | about 11.0% |

![0.3-envelope-lag.png](../../figures/0.3-envelope-lag.png)
![0.3-envelope-fast.png](../../figures/0.3-envelope-fast.png)

These are grid counts, not an exact continuous area. Compare lag/no-lag at the SAME gains within each row. The envelope runner uses dt_plant = 1 ms and dt_ctrl = 0, meaning an effective controller period of 1 ms. Preserve that period explicitly when checking convergence; the baseline/windup runners instead use 0.5 ms.

At the slow setting, a roughly 10 ms servo has relatively little effect compared with a correction lasting hundreds of milliseconds. At faster gains the lag costs more. That does not create a universal speed where lag suddenly starts mattering.

The envelope uses PID + conditional anti-windup. The PD cubic alone does not certify these results. The counts have not been rerun for this documentation pass and need reproducible outputs before closing the phase.

takeaway: report the classifier, controller, timing, and initial states along with the picture.

Connected: [Phase 0.3 No. 18 Comparing Lag and No Lag](Phase%200.3%20No.%2018%20Comparing%20Lag%20and%20No%20Lag.md) · [Phase 0.3 No. 21 Clamp Time vs Near Rail Time](Phase%200.3%20No.%2021%20Clamp%20Time%20vs%20Near%20Rail%20Time.md) · [Phase 0.3 No. 27 Connecting Servo Lag Back to Gains](Phase%200.3%20No.%2027%20Connecting%20Servo%20Lag%20Back%20to%20Gains.md)

## Graph-by-graph analysis

[envelope-lag](../../analysis/phase-0.3-graphs.md#09-envelope-lag), [envelope-fast](../../analysis/phase-0.3-graphs.md#10-envelope-fast).
