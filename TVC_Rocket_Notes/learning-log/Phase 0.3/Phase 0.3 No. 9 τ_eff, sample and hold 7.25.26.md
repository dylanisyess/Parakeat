> [!important] Review correction — 2026-11-17
> τ_eff = τ + h/2 is an approximation, not the exact sampled boundary. 400 Hz is slower than 1 kHz, not an increased control rate. Hardware rate limits require measurements. An exact servo update does not remove coupled-plant integration error. See [phase-0.3-index](../phase-0.3-index.md) for the connected current drafts. Original text is retained below as learning history.


Our controller samples at t, computes, and holds it until t + Δt. A controller that runs every 5ms has outputs age ranging 0-5ms which has an average age of 2.5.

τ_eff = τ + Δt_ctrl/2

This is essentially saying that the delay from the controller adds onto servo delay

We do not want to hold and store the sample in a cycle because that would delay the compute and write to the servo by one cycle. Instead, we need to read, compute, and write in one pass using this cycle's sample. An extra Δt sneaks in when they're separated, usual culprits include split tasks, interrupt driven sensors (sensor signals when new data arrives, controller doesnt check till next loop) , double buffered PWM (use two registers, one to store/hold instructions, one active one to send to pwm, helps sync pwm but delays to next period boundary), and RTOS scheduling that doesnt order the tasks the way you assumed.

In my sim, I saw limit cycling (sustained fixed frequency oscillation) at 114 rad/s, different from the predicted 132 rad/s. There is an extra delay of 1.7ms, which could be attributed to sampling delay (hypothesis).

Control step (Δt_ctrl) determines how frequently the controller reads sensors and changes its command
Plant integration step (Δt_plant) is how frequently the simulator updates the rocket and servo states
usually Δt_plant < Δt_ctrl

The plant step must be small: Δt_plant < τ/10 because the integrator itself is lag. If Forward Euler on the servo gives δ⁺ = δ + (Δt/τ)(δ_cmd − δ), which is numerically unstable for Δt > 2τ and badly inaccurate well before that. Δt_plant < τ/10 is just a reasonable starting heuristic

We cannot increase control step to something like 400Hz because servo and imu constraints, derivative noise, and cpu budget
