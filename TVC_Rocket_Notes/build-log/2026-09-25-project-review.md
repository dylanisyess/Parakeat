# Project review — 2026-09-25

Review requested by Dylan: structural flaws, remaining Phase 0.3 learning, and the overall project idea. This records findings and proposed next steps, not new decisions on Dylan's behalf. Original learning notes and simulation code were left intact.

## Assessment

The simulation-first, documented open-source control-stack project is sound. Keeping propulsive landing optional is sensible. The main current problem is conflicting explanations and evidence, rather than a need to replace the simulator. Phase 0.3 needs consolidation before its graphs become a public result.

Good foundations already present: one shared simulation loop; explicit torque sign convention; measured-rate derivative feedback; separate raw, limited, and delivered commands; a zero-lag reference; analytic and sampled-model checks; and experiments intended to disprove initial explanations.

## Fix before calling Phase 0.3 complete

### 1. Reconcile the stability boundary and superseded figures

For PD, zeta = 0.7, tau = 0.0106 s:

| Quantity | Result | Meaning |
| --- | --- | --- |
| Continuous-time cubic boundary | 132.0755 rad/s | Ideal continuously updated PD, no clipping |
| Substituting tau + dt_ctrl/2, dt_ctrl = 1 ms | 126.1261 rad/s | Low-frequency delay approximation, not an exact boundary |
| Exact sampled model, dt_ctrl = 1 ms | 116.2915 rad/s | Eigenvalues of the sampled state-transition matrix reach the unit circle |
| Old approximately 114 result | Experiment-dependent | A finite-window, large-disturbance classification; not interchangeable with linear onset |

Recomputed the exact sampled boundary using `sim/lc_tools.py`. Its critical oscillation frequency is 121.1798 rad/s: distinguish the gain-design parameter wn from the actual oscillation frequency.

`decisions/servo-lag.md` still reports approximately 128 rad/s and says wn = 120 decays. `sim/test_regression.py` instead tests growth at wn = 120 and a sampled boundary of 116.29. The old `0.3-onset-window.png` still labels wn = 122 as below the boundary. These statements need their numerical-model settings and limitations reconciled; a coarse-step simulation can behave differently from the exact sampled system.

There is also a concrete measurement flaw: `_linear_onset()` in `sim/servo_lag.py` calls an initial angle of 0.1 degrees non-saturating. At wn = 120 its initial command is **10.4533 degrees**, exceeding the 5-degree limit. `limit_cycle.py` recognizes this and uses a much smaller initial angle. Retire or correct the old experiment and its conclusions before interpreting its plot as linear stability evidence.

### 2. Separate numerical convergence from repeatability

The saved `out/s6_table.md` explicitly reports failed solver-step invariance at fixed wn = 125. The newer analysis already recognizes this issue. Exact repeatability at one step size does not show that an orbit is a property of the intended physical model.

For an important stability claim, hold controller period, physical parameters, gains, and initial state fixed while refining only the plant step. Compare unsaturated growth against the exact sampled model. If a nonlinear amplitude or mode-locking claim remains step-sensitive, label it unresolved or specific to that discretization. Changing wn to remain at the same fraction of each numerical onset is a useful additional experiment, but it changes the controller and cannot replace the fixed-controller convergence test.

The tau/10 guard is a starting accuracy heuristic, not proof of convergence. The servo update is exact for a held input; the coupled plant update is still approximate.

### 3. Correct the scope of several learning-note conclusions

- **No. 7 / No. 7b:** 1/(3 tau) bounds the slowest asymptotic modal decay rate for the stated continuous-time PD cubic. It has units of inverse seconds, not settling time. It is not a universal bound for every controller. No. 7b's scope paragraph says this correctly, but its closing claim that no Phase 0.6 controller can change it overreaches. Servo-state feedback changes the polynomial; repeated poles and response coefficients also affect finite-time settling.
- **No. 12:** do not retain the blanket advice that lowering gains cannot help a saturated, oscillating loop. Scaling Kp and Kd together and changing wn at fixed zeta are different changes. The latter changes Kp quadratically and Kd linearly, hence the switching behavior and stability condition. Neither is a universal recovery guarantee.
- **No. 12:** keep the amplitude at the *clamp input* separate from the attitude amplitude. In harmonic balance, `1 + N(B)G(jw) = 0` still has amplitude dependence when `N(B) ~ 4 delta_max/(pi B)`. Multiplying through gives `B = -(4 delta_max/pi)G(jw)`, not disappearance of amplitude from the complete balance. Phase can determine frequency first and magnitude then determines amplitude. This approximation does not prove existence or attraction of a sampled nonlinear orbit.
- **No. 12:** the fundamental harmonic dominates approximately; it is not the only harmonic that drives the response. Distinguish fundamental amplitude from peak amplitude. Sampled systems can show locking, but sampling does not require every oscillation frequency to lie on a fixed grid.
- **No. 11:** firmware-clamp-based anti-windup is a consistent choice for this model. However, actuator-tracking feedback does not necessarily destroy steady-state bias rejection: at a constant attainable equilibrium, actual and requested position coincide. Its transient effect depends on its design.
- **No. 9:** tau_eff is approximate. Increasing control frequency reduces the control period; 400 Hz is slower than the current 1 kHz configuration. Real rate limits need measured hardware evidence, not a categorical claim that 400 Hz is impossible.

Reference for describing-function assumptions and input-amplitude dependence: [MathWorks describing-function analysis](https://www.mathworks.com/help/slcontrol/ug/describing-function-analysis-of-nonlinear-simulink-models.html).

### 4. Keep PD theory separate from PID results

The cubic derivation applies to Ki = 0. The envelope and windup experiments use an integrator. In the unsaturated, continuous-time, small-angle model, PID adds a fourth state:

`tau*s^4 + s^3 + k*Kd*s^2 + k*Kp*s + k*Ki = 0`.

With positive gains, the additional stability restriction is

`Ki < k*Kp*(Kd - tau*Kp)`.

This follows from the quartic Routh condition; the cubic PD restriction alone does not certify PID. The nominal wn = 6, zeta = 0.7, Ki = 0.3 example has four stable continuous-time roots, so this is a missing explanation rather than evidence that the baseline is unstable. It still needs sampled/nonlinear validation for those claims.

## Remaining Phase 0.3 learning

Your notes already cover late correction, effective inertia, poles, cubic Routh, clamp ordering, anti-windup, and limit-cycle terminology. Their presence is evidence of work, not a test of understanding. Before moving on, explain these six things in your own words:

1. Why delayed P can add energy, why delayed D also changes the reduced model, and why a higher modal damping ratio does not mean lag is generally beneficial.
2. Which states belong to PD + servo versus PID + servo, and which stability result applies to each experiment.
3. The distinction between design wn, measured ringing frequency, modal damping ratio, decay rate, and settling time.
4. Why physical servo lag, controller sampling, and numerical integration are three different effects, and how changing only one isolates it.
5. How to distinguish a slowly decaying transient, growing oscillation, and attracting periodic orbit. A flat-looking trace over a short window is insufficient.
6. What an envelope plot actually certifies: this controller, these initial servo/integrator states, this time horizon, and these angle thresholds. It is not the global recoverable set or a flight-safety certificate.

### Graph writeups to finish

Write one short analysis per scientific question; several related plots can share an analysis.

| Group / figure names in `figures/` | Explain | Priority |
| --- | --- | --- |
| `0.3-baseline-lag.png`, `0.3-zeta-sweep.png`, `0.3-zeta-eff-formulas.png` | Why the baseline barely changes; crossover; approximation validity | Core |
| `0.3-wn-sweep.png`, `0.3-wncrit-vs-invtau.png` | Practical design criterion versus continuous instability; all three modes | Core; qualify numerical results |
| `0.3-onset-window.png`, `0.3-onset-vs-invtaueff.png` | Separate old conclusions from exact sampled onset and finite-window effects | Core; reconcile first |
| `0.3-windup-lag.png` | Command-clamp time versus delivered near-rail time; which signal gates integration | Core |
| `0.3-envelope-lag.png`, `0.3-envelope-fast.png` | Compare identical gains with/without lag; quantify loss and classifier assumptions | Core |
| `0.3-sigma-vs-theta0.png`, `0.3-lc-traces.png`, `0.3-mode-locking.png` | Growth, repeatability, initial-condition dependence, and solver sensitivity | Extension; essentials of transient classification are core |
| `0.3-amp-vs-deltamax.png`, `0.3-amp-vs-omega.png`, `0.3-amp-collapse.png`, `0.3-ridge-and-p3refit.png`, `0.3-lag-corrected-amplitude.png` | Assumptions behind scaling, measured frequency, fundamental versus peak amplitude, failed predictions | Extension |

For each analysis: state the question, your prediction, fixed/changed parameters, quantitative observation, mechanism, limitation, and what changes in the design as a result. Mark superseded figures explicitly. You do not need a complete nonlinear bifurcation study to finish an actuator-lag milestone.

## Overarching roadmap gaps

### Estimation during powered flight

`Phases.md` calls the accelerometer an absolute reference. It measures specific force: schematically `f_body = R^T(a_world - g_world)` plus bias/noise. R maps body coordinates into world coordinates. With negligible translation it can provide tilt information; during thrust-driven acceleration it cannot simply be interpreted as gravity. A complementary or Kalman filter does not remove that ambiguity by its name alone.

Keep the bench tilt-filter exercise, but require a separate powered-flight sensor model and validation before flight. Include bias, translational acceleration, sensor alignment, vibration, and timing. [NXP AN3461](https://www.nxp.com/docs/en/application-note/AN3461.pdf) explains the measurement and the no-linear-acceleration assumption for tilt sensing.

### Bridge from a pivot to free flight

The detailed plan mentions a second axis, but the numbered Phase 0 exit criteria do not make the full transition explicit. Before free flight, add translational motion, coupled attitude dynamics, frame conventions and roll behavior, changing mass/CG/inertia, and relevant aerodynamic forces/torques. A pivot introduces its own gravity/friction dynamics. A single gimbaled thrust vector does not independently command roll torque; EDF reaction torque also needs consideration.

The EDF hopper additionally needs altitude/velocity/position control, throttle dynamics, adequate thrust relative to weight, and landing logic. Attitude stabilization alone does not establish hopping or landing capability. Treat the hopper as its own optional project stage, not an automatic proof that the rocket controller transfers unchanged.

### Motor burn, verification, and deployment gates

For 0.4, state explicitly whether only T varies and other mass properties remain fixed. In general `k(t) = T(t)L(t)/I(t)`. As thrust disappears, control authority disappears; success cannot mean maintaining arbitrary attitude indefinitely at zero thrust. Define what is expected near burnout and the transition out of powered control.

Before hardware/free flight, add measured actuator identification (including slew limits and load), parameter uncertainty tests, timing tests, and flight-state/recovery/fault handling to the milestone criteria. Stability in one ideal simulation is a necessary early check, not sufficient qualification.

### Contribution and controller comparison

Open, understandable, reproducible engineering remains a worthwhile contribution. However, open TVC flight software already exists; for example [TVC-Rocket-Flight-Code](https://github.com/tomkuttler/TVC-Rocket-Flight-Code) publishes MIT-licensed ascent-control code. This is evidence of prior work, not an endorsement or validation of it. BPS being closed does not establish an empty field.

Differentiate Parakeat through explanations a learner can follow, reproducible experiments, honest failed predictions, and measured validation. Do not presume LQR/LQI wins: on the ideal two-state plant LQR feedback has the same angle/rate structure as PD. Augmenting states or optimizing gains can matter, but compare under the same actuator limits, sensor information, disturbances, and metrics. Novel research claims would require a specific question and supporting evidence beyond releasing code.

## Documentation structure

Choose one current status page and one phase ladder, with links from the rest. The overview says no repository exists, the README still leaves 0.2 unchecked, and AGENTS.md points to `vault/` and a missing root plan. The actual full plan is `private/plan/build-plan.md`. The README's initial figure path is obsolete. Private-plan details also cannot substitute for a public roadmap in an open-source project.

Recommended next action: reconcile 0.3 evidence and complete the five core graph-analysis groups, then move to 0.4. Capture interesting unresolved mode-locking questions as optional follow-ups rather than expanding the completion gate indefinitely.

## Review validation

Read the project overview, public and private plans, decisions, Phase 0.3 learning notes, simulation/analysis code, and saved analysis table; visually inspected the old/new onset figures and lag-corrected amplitude figure. Recomputed the sampled boundary and nominal PD/PID roots. **All 26 existing regression checks passed.** This confirms the pinned results at their configured numerical steps; it does not resolve the documented convergence limitations. Exhaustive figure sweeps were not rerun, and this review does not validate hardware readiness.

The default Python lacked numpy; the bundled Python had numpy but lacked matplotlib. Review dependencies were installed only under ignored `out/review-deps` and used with the bundled interpreter. No simulation code or existing learning notes were changed.
