# TVC Rocket — An Open Thrust-Vector Flight Control Stack

An open-source thrust-vector-control (TVC) flight control system for model rockets,
developed simulation-first and documented as it's built.

**The control system is the project.** The rocket is the demonstrator. Existing hobby
TVC rockets — most notably [BPS.space](https://bps.space) — publish their hardware but
keep the flight software closed. This repository is an attempt to fill that gap: an open,
readable, thoroughly documented control stack, including the derivations and the reasoning
behind every design decision, not just the finished code.

> **Status: Phase 0 — simulation and control design.**
> Nothing has flown. Nothing should fly until it is stable in simulation.

---

## Current result

A minimal single-axis (pitch) rigid-body simulation with a gimbaled thrust vector and a
PID attitude controller, recovering from a 10° initial disturbance.

![Pitch response](figures/pitch_pid_response.png)

Four runs, chosen to isolate what each control term actually does:

| Run | Behavior | Why |
|---|---|---|
| **P only** | Oscillates forever, constant amplitude | No energy is removed from the system |
| **PD** | Settles in ~1 s, ~5% overshoot | Rate feedback provides damping |
| **PD + bias torque** | Settles at **9.7° off target** | PD needs a standing error to fight a constant torque |
| **PID + bias torque** | Settles at **0°** | The integrator winds up an offset that cancels the bias |

Peak gimbal command in the PD run was 2.6° — comfortably inside the ±5° a real gimbal
allows, which is the first sign the gains are physically realizable.

---

## The model

The rocket is treated as a rigid body rotating in one plane. The state is the pitch angle
θ and the pitch rate θ̇.

Thrust `T` leaves a nozzle gimbaled by angle `δ` from the body axis, at a moment arm `L`
below the center of gravity. The component of thrust perpendicular to the body,
`T·sin δ`, applies a torque:

```
I · θ̈ = T · L · sin δ
```

For small gimbal angles (real gimbals are limited to roughly ±5°), `sin δ ≈ δ`, giving a
linear plant:

```
θ̈ = (T·L / I) · δ  =  k · δ
```

This is a **double integrator**: gimbal angle sets angular *acceleration*, which integrates
twice to reach angle. That structure is the whole reason the control problem is nontrivial.

### Why proportional control alone cannot work

With a PID controller `δ = Kp·e + Ki·∫e dt + Kd·ė` and P-only gains, the closed loop becomes:

```
θ̈ + k·Kp·θ = 0
```

An undamped oscillator — a mass on a spring with no friction. The P term supplies a
restoring force but **nothing dissipates energy**, so the rocket rocks back and forth
indefinitely. Increasing Kp makes it oscillate *faster*, not better. On a double-integrator
plant, rate feedback is not optional.

Adding the derivative term:

```
θ̈ + k·Kd·θ̇ + k·Kp·θ = 0
```

### Choosing gains on paper, not by trial and error

Comparing the closed loop to the standard damped oscillator
`θ̈ + 2ζωₙ·θ̇ + ωₙ²·θ = 0` lets the gains be solved for directly:

```
Kp = ωₙ² / k
Kd = 2·ζ·ωₙ / k
```

Pick the closed-loop behavior you want — ωₙ (how fast it corrects) and ζ (how damped) —
and the gains follow. This repo uses ωₙ = 6 rad/s and ζ = 0.7 (fast, ~5% overshoot).
This is pole placement, and it's the conceptual bridge to LQR later: choose the dynamics,
solve for the gains.

The **integral term** does nothing against a pure initial-angle disturbance. It exists to
cancel *constant* torque biases — a crooked motor mount, a CG offset — which are guaranteed
on real hardware.

### Sign conventions (read this before touching hardware)

Positive `δ` is **defined** as the gimbal deflection that produces positive pitch torque.
That's a legal shortcut in simulation, but on real hardware the mapping from servo command
to physical torque direction must be verified by hand.

A reversed sign turns negative feedback into positive feedback. The vehicle does not
oscillate — it **diverges immediately**. This is one of the most common first-flight failures.

---

## Running it

Requires Python 3.11+.

```bash
pip install numpy matplotlib
python sim/pitch_1dof.py
```

### Things worth trying

The fastest way to build intuition is to change one parameter, predict the result, then run it:

- Set `zeta = 0.2` → the response should overshoot hard and ring several times.
- Set `wn = 12` → the controller gets faster, but watch the gimbal command blow past the
  ±5° limit. That's the simulation telling you it's demanding more than real hardware can give.

---

## Roadmap

Each rung is a real, showable result, and de-risks the next.

- [x] **0.1** — 1-DOF pitch dynamics + PID, stable in simulation
- [ ] **0.2** — Enforce ±5° gimbal saturation
- [ ] **0.3** — Servo lag (first-order, ~15 Hz bandwidth); the gimbal cannot move instantly
- [ ] **0.4** — Real motor thrust curve, so control authority varies mid-burn
- [ ] **0.5** — IMU sensor noise
- [ ] **0.6** — LQR / LQI, benchmarked against PID
- [ ] **0.7** — State estimation: complementary filter, then Kalman (gyro + accel + mag)
- [ ] **1** — Avionics bring-up; attitude estimate verified on the bench
- [ ] **2** — Electric ducted fan (EDF) thrust-vectoring test stand — holds attitude, rejects disturbances
- [ ] **3** — EDF hopper: untethered, self-stabilizing, lands upright
- [ ] **4** — Solid-motor flight with TVC-stabilized ascent

Development is deliberately **simulation-first**, then EDF, then solid motors. Solid motors
burn for 1–3 seconds, can't be throttled, and leave you with an unstable unpowered projectile
after burnout — a terrible place to *learn* control. The controller gets good on safe,
reusable, throttleable hardware first.

---

## Repository layout

```
sim/                      Simulation and control code
TVC_Rocket_Notes/         Obsidian vault — design decisions, control-theory log, build log, figures
TVC_Rocket_Notes/figures/ Plots referenced by this README
CLAUDE.md                 Project context and working 

conventions
```

The notes folder is not an afterthought. The derivations, the decisions, and the record of
what didn't work are as much the contribution as the code.

---

## Safety

Model rocketry is only safe inside an established framework. This project follows the
NAR/Tripoli safety code, uses commercial motors only, and flies exclusively at sanctioned
club launch sites. Motors up to class G are model-rocket class; H and above are high-power
and require certification.

**Do not fly a thrust-vectored, finless rocket without a club, a sanctioned site, and adult
supervision.** A finless vehicle depends entirely on its software to stay pointed in a safe
direction, which is precisely why the software is developed in simulation first, and why
every line of the control path in this repo is documented rather than pasted.

---

## License

Apache 2.0. Use it, fork it, fly it — safely.
