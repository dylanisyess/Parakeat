# Parakeat

**Model-based thrust-vector control, developed in simulation and explained as it is built.**

Parakeat is an open-source TVC controls project. Its goal is to make the path from a vehicle model to controller gains understandable and reproducible: derive the gains, test actuator and timing constraints, and document where the model stops being reliable. The rocket is the eventual demonstrator; the control system and its explanations are the contribution.

**Current stage:** single-axis simulation. Gimbal saturation and anti-windup are implemented; Phase 0.3 adds servo lag and sampled-control analysis and has been validated (measurement fixes, fixed-controller convergence study, reproduced headline results — see the [validation record](TVC_Rocket_Notes/phase-0.3-validation.md)). This is not flight-ready software.

[Graph analysis](TVC_Rocket_Notes/analysis/phase-0.3-graphs.md) · [Learning notes](TVC_Rocket_Notes/learning-log/phase-0.3-index.md) · [Roadmap](TVC_Rocket_Notes/Phases.md) · [Validation](TVC_Rocket_Notes/phase-0.3-validation.md) · [Contributing](CONTRIBUTING.md)

## What is implemented

- One shared pitch simulation with constant thrust and rigid-body rotational dynamics.
- PD gains derived from control effectiveness and a desired response; an optional integral term for bias rejection.
- A configurable gimbal limit, conditional integration, and back-calculation anti-windup.
- A first-order servo model with separate raw, limited, and delivered commands.
- Separate controller and plant time steps, continuous PD pole analysis, and a sampled linear reference model.
- Recoverable-initial-condition sweeps and exploratory nonlinear oscillation experiments.

The intended gain-design workflow is still being developed. The current code derives **Kp and Kd**; **Ki is supplied**, and all gains depend on the assumed vehicle and actuator model.

## What Phase 0.3 shows

Servo lag adds a state to the loop. Its effect depends on the gains, sampling, and operating regime; it cannot be summarized by “subtract some damping.”

![Continuous PD damping versus design natural frequency: cubic roots and two approximations](TVC_Rocket_Notes/figures/0.3-zeta-eff-formulas.png)

*This is a continuous, unclipped PD calculation. The black curve is the cubic-root reference for that model. The roughly 18 rad/s marker is a chosen pole-separation criterion, not a universal operating limit. The low-frequency approximation fails as the requested response becomes faster. [Read the analysis](TVC_Rocket_Notes/analysis/phase-0.3-graphs.md#03-zeta-eff-formulas).*

Three stability numbers describe **different models**, at design damping ratio 0.7 and servo time constant 10.6 ms:

| Model | Critical design natural frequency |
|---|---:|
| Continuous PD with first-order servo | 132.0755 rad/s |
| Approximation using servo time constant + half the controller period | 126.1261 rad/s |
| Sampled PD with a 1 ms held command | 116.2915 rad/s |

The last value comes from the sampled transition matrix, and the simulator reproduces it (Richardson-extrapolated 116.2898 rad/s, −0.001 %). The lumped τ + h/2 rule misses most of the sampling effect: the true reduction from 132.08 is 2.65× larger than it predicts. It is a local, small-angle, unsaturated **PD** boundary, not a safe gain recommendation or a certification of the **PID** envelope experiments.

**Numerical caution:** coarse plant steps make the simulator *optimistic* — at dt = 1 ms with a 1 kHz controller it reports stability up to 138.5 rad/s. Analysis runs use dt = 31.25 µs ([convergence study](TVC_Rocket_Notes/phase-0.3-validation.md#3-convergence-study-simphase03_convergencepy)). Also, a response that ends inside an attitude band is not proof of stability: above the boundary the gimbal can keep hitting its limit while the attitude error stays below 0.1°.

For the slower baseline (design natural frequency 6 rad/s, damping ratio 0.7), a matched 10° disturbance comparison gives overshoot **0.4598° without lag** and **0.4652° with lag** (+1.19 %), with a 0.5 ms controller period and a 31.25 µs plant step. Configurations and results are saved in the [documentation snapshot](TVC_Rocket_Notes/results/phase-0.3/documentation-snapshot.json).

All Phase 0.3 figures have [individual analyses](TVC_Rocket_Notes/analysis/phase-0.3-graphs.md). Core figures were regenerated with the validated tooling; nonlinear limit-cycle findings remain **provisional** ([why](TVC_Rocket_Notes/decisions/limit-cycles.md)).

## Run locally

The current validation used Python 3.14 with NumPy 2.5.1. The code uses NumPy and Matplotlib; other Python versions have not been certified by this documentation pass.

```powershell
python -m pip install -r requirements.txt
python sim/test_regression.py
python sim/pitch_1dof.py
```

The regression harness runs independently of plotting. The pitch demo writes diagnostic plots to ignored `out/`.

To reproduce the numerical report used by the documentation:

```powershell
python sim/phase03_snapshot.py
```

This reruns every headline comparison (including the envelope grids, ~25 min on 8 cores), regenerates the core figures and writes a JSON snapshot with each experiment's configuration, results, environment and source revision. `python sim/phase03_convergence.py` reruns the convergence study (~15 s).

| Script | Purpose | Output / caveat |
|---|---|---|
| `sim/pitch_1dof.py` | Saturation and anti-windup examples | Diagnostic plots in `out/` |
| `sim/test_regression.py` | Regression pins [R] and validation checks [V] | 38 checks (18 R, 20 V) |
| `sim/phase03_snapshot.py` | Reproduces all Phase 0.3 headline results and core figures | JSON in `TVC_Rocket_Notes/results/phase-0.3/` |
| `sim/phase03_convergence.py` | Fixed-controller plant-step convergence vs exact sampled model | JSON + `0.3-convergence.png` |
| `sim/servo_analysis.py` | Continuous roots and approximation plots | Overwrites curated figures |
| `sim/servo_lag.py` | Experiment functions used by the snapshot | Expensive sweeps |
| `sim/limit_cycle.py s2` | Linear onset vs controller period (s3–s8: provisional nonlinear sections) | Can take substantial time |

Running `limit_cycle.py` without a recognized section runs all sections. Some reanalysis sections require earlier saved results. Consult the [figure register](TVC_Rocket_Notes/build-log/phase-0.3-figure-register.md) before regenerating artifacts.

## Model and controller

The current model rotates in one plane:

$$I\ddot\theta = TL\sin\delta_{act} + \tau_{bias}, \qquad k=\frac{TL}{I}.$$

For a fixed target, the controller uses angle error and measured angular rate:

$$\delta_{raw}=K_p(\theta_{ref}-\theta)-K_d\omega+i,\qquad K_p=\frac{\omega_n^2}{k},\quad K_d=\frac{2\zeta\omega_n}{k}.$$

These gain formulas match the ideal small-angle, no-lag PD model. The servo changes the actual modes; clipping further invalidates a purely linear description. When enabled, the integral contribution `i` accumulates `Ki * error`, subject to the selected anti-windup rule.

The default chain is **controller → firmware clamp → servo lag → delivered gimbal**. The servo follows the limited command with time constant 10.6 ms, an assumed approximately 15 Hz small-signal bandwidth. Setting `tau_servo=0` bypasses the lag.

The servo update is exact for a held target over a plant step. The rigid-body update uses **semi-implicit Euler: rate first, then angle**. Exact servo integration does not make the coupled simulation exact.

**Sign convention:** positive gimbal angle produces positive pitch torque. The derivative term uses measured rate, not a numerical derivative of noisy angle. The servo-to-torque sign must eventually be verified physically; reversing it reverses the feedback.

## Validation status

Phase 0.3 validation is recorded in [phase-0.3-validation](TVC_Rocket_Notes/phase-0.3-validation.md): an audit of every metric and test, target-relative metrics read at controller sample instants, explicit fit status (a failed fit is never counted as stable), a single source for actuator limits, and a convergence study showing the simulator converges at first order to the exact sampled-data model. Headline comparisons were reproduced with their configurations and source revision saved.

Nonlinear experiments (limit cycles, mode locking, amplitude laws) are retained as **provisional** research observations; see [limit-cycles](TVC_Rocket_Notes/decisions/limit-cycles.md).

## Roadmap

| Stage | Status | Scope |
|---|---|---|
| 0.1–0.2 | Implemented | Pitch dynamics, derived PD gains, saturation, anti-windup and recovery grid |
| 0.3 | Validated | Servo lag, sampling, evidence consolidation and convergence |
| 0.4–0.7 | Planned | Thrust curve, sensor noise, LQR/LQI comparison and state estimation |
| 1–2 | Planned | Avionics identification and constrained EDF test stand |
| 3–4 | Future | Optional EDF hopper; eventual TVC-stabilized rocket ascent |

Propulsive landing is a stretch goal. A pitch simulation is not a flight model: translation, coupled attitude and roll behavior, changing mass properties, sensor behavior and recovery logic remain later work. See the [phase ladder](TVC_Rocket_Notes/Phases.md).

## Documentation and AI assistance

The notes record derivations, predictions, corrections and unresolved questions. AI tools assist with implementation, analysis and drafting. AI-assisted learning notes are labelled as drafts for the author's review; generated prose is not evidence of personal understanding or hardware validation. The control loop, dynamics and estimator must remain explainable and reviewable.

| Location | Contents |
|---|---|
| `sim/` | Simulation, analysis, regression checks and report generation |
| `TVC_Rocket_Notes/analysis/` | GitHub-readable graph analysis and validation status |
| `TVC_Rocket_Notes/learning-log/` | Connected concept notes, also readable in Obsidian |
| `TVC_Rocket_Notes/decisions/` | Modeling choices and rationale |
| `TVC_Rocket_Notes/figures/` | Curated figures |
| `TVC_Rocket_Notes/results/` | Retained numerical evidence |
| `out/` | Ignored scratch output |

## Use and license

This repository is for simulation and learning. It has not been qualified for flight or hardware control. Simulation stability is one early check, not sufficient flight validation.

Licensed under [Apache 2.0](LICENSE).
