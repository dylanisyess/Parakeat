# Phase 0.3 handoff — servo lag and sampled control

Regenerated at the Phase 0.3 close-out on 2026-11-17. It replaces the earlier [superseded prompt](phase-0.3-claude-prompt.md). It is for whoever starts Phase 0.4, including Claude Code: what Phase 0.3 established, what it did not, and the rules that keep its evidence valid. Full evidence is in [phase-0.3-validation](../phase-0.3-validation.md).

## Model as built (unchanged during validation)

- **Plant:** pitch only, I·θ̈ = T·L·sin δ_act + τ_bias, with constant thrust (k = T·L/I = 137.76 s⁻²).
- **Controller:** PD/PID with pole-placement gains Kp = ω_n²/k and Kd = 2ζω_n/k. Derivative action uses the measured rate.
- **Timing:** ZOH controller at period h. Measurement and command happen at the same instant, with no extra compute delay.
- **Actuator chain:** firmware clamp ±5° → first-order servo (τ = 10.6 ms) → delivered gimbal. Anti-windup is keyed on the firmware clamp.
- **Sign:** positive δ produces positive pitch torque. This must be verified on hardware.
- **Integrator:** semi-implicit Euler (rate, then angle) with an exact servo step.

## Established (validated against an independent prediction)

| Result | Value | Evidence |
|---|---|---|
| Exact sampled PD boundary, ζ = 0.7, τ = 10.6 ms, h = 1 ms | **116.29 rad/s** (simulator, Richardson: 116.2898) | convergence study, test V1 |
| Continuous boundary / lumped τ + h/2 estimate | 132.08 / 126.13 rad/s | analytic |
| Sampled reduction vs lumped prediction | 2.65× at 1 ms (2.79× at 0.5 ms, 2.43× at 2 ms) | `task_onset_linear` |
| The simulator converges at first order to the exact sampled model | observed order 0.99–1.03; limit within 0.08 % | `phase03_convergence.py` |
| Damping crossover: lag erodes ζ below 1/√2 and improves it above (ω_n = 6) | ζ_eff = 0.4812 / 0.6983 / 0.9243 at design 0.5 / 0.7 / 0.9, matching exact | Prony on controller samples |
| Baseline ω_n = 6 lag cost | overshoot +1.19 % (0.4598° → 0.4652°) | snapshot |
| Lag lengthens firmware clamping and shortens near-rail time (conditional AW) | 112.0 → 133.5 ms; 114.0 → 92.0 ms | snapshot |
| Recoverable envelope (PID), ω_n = 6 / 40 | lag loses 0.7 % / **15.2 %** of 3,721 grid points (2616 → 2597 / 2219) | snapshot |

## Safety-relevant lessons

1. **Coarse plant steps are optimistic.** With a 1 kHz controller, dt = 1 ms reports stability up to 138.5 rad/s, 19 % past the real sampled boundary. Use `PRODUCTION_DT` = 31.25 µs, and use Richardson extrapolation or the exact model for anything near a boundary.
2. **Settling inside a band is not stability.** Above the boundary, a 10° disturbance can end inside the 0.5° band while the gimbal is on the clamp about 70 % of the time. Always report actuator activity next to attitude metrics.
3. **A missing measurement is not a stable measurement.** Fits return INDETERMINATE, which is never read as "decayed".

## Not established (PROVISIONAL or out of scope)

- Limit cycles, distinct attracting orbits, mode locking, and amplitude laws: see [limit-cycles](../decisions/limit-cycles.md).
- Any PID stability guarantee: the sampled analysis is for PD, and envelope and windup runs are PID experiments.
- A maximum safe flight gain. The ~18 rad/s pole-separation figure is a design criterion, not a limit.
- Hardware: servo identification, sign verification, sensor effects.

## Rules for Phase 0.4 and later

These are encoded in `CLAUDE.md` under "Simulation-evidence rules":
- read metrics and fits at controller instants, relative to the target;
- state the controller period explicitly;
- the plant dt must divide the controller period;
- take clamp activity from `h["clamp_active"]`, and have "linear" runs assert zero clamp ticks;
- keep regression and validation tests apart.

For Phase 0.4 (thrust curve), k becomes time-varying. The exact sampled model then becomes a time-varying discrete system, so stability at a frozen k is only a local check. State which of T, L and I vary.

## How to reproduce

```
python sim/test_regression.py        # 38 checks (18 regression, 20 validation)
python sim/phase03_convergence.py    # convergence study (~15 s)
python sim/phase03_snapshot.py       # all headline results + core figures (~25 min, 8 cores)
python sim/limit_cycle.py s2         # linear onset vs controller period
```

Results are in `TVC_Rocket_Notes/results/phase-0.3/` and figures in `TVC_Rocket_Notes/figures/`.

## Open questions for Dylan (explain-back)

- Why does a ZOH at 1 ms lower the boundary by 15.8 rad/s, when "half a sample of delay" predicts only 5.9?
- Why must a coarse plant step bias the boundary *upward* (optimistic), and how would you check a new integrator for the same problem?
- In the ω_n = 120 run, what is the gimbal doing while the attitude error is under 0.1°, and what would that do to a real servo?
