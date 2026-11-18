

ωₙ = Chosen correction speed (measured in rad/s)
Chosen value = 6 rad/s

it describes how fast the rocket is able to adjust for an error
we choose how fast we want it to be to determine other values, like kP

The correction speed will describe how many wobbles the rocket will do per second.
2pi (one circle) = 6.28 radians
6 rad/s (chosen value) / 6.28 radians = 0.95 cycles/sec
The rocket will wobble once per 0.95 seconds
On the undamped (p only) graph that the sim gives, you should be able to count the peaks and determine that the rocket wobbles once per 1/0.95 = 1.05 seconds 

We want a higher correction speed because the motor only burns for a set period of time after launch, for my project, we assumed around 2.5 seconds for the model rocket that I'm building. Which means that we can only adjust around twice. However, a higher ωₙ means more gimbal demand, which we have a constraint for (roughly +- 5 degrees)

ωₙ computes the kP value in PID that we use ([[Phase 0.2 No. 1 PID controller 2026.7.12]])
ωₙ²/k = kP
36/137.8 = 0.26

ζ = dimensionless measure that controls how much overshoot and ringing the rocket has when adjusting
ζ < 1 -> underdamped, overshoots, too low = too much overshooting
ζ = 1 -> goes to target angle without overshooting at all 
ζ > 1 -> does not overshoot at all, but this also means that it will slowly approach target angle, which causes adjustment to be slower
ζ = 0.7 (what I chose) Engineers choose this instead of 1 because it is actually faster if you allow slight overshooting (0.7 = 4.3% overshoot, 0.8 = 1.5%)
 and accounts for physical delays and efficiency
 
A damped system is an oscillating or vibrating system whose motion decreases in amplitude over time due to energy dissipation.

Settling time ≈ 4/(ζωₙ) = 4/(0.7 × 6) = 0.95 sec (coincidence that it is the same as wobbles/sec)
In the damped system, the wobble's amplitude shrinks exponentially. It decays at a rate set by ζωₙ (damping strength × correction speed). Exponential decay never technically reaches zero, so engineers picked a convention: "settled" = amplitude down to ~2% of where it started, which an exponential reaches after 4 of its characteristic decay times. 

On the graphs you should be able to see that it settles around 0.95 seconds.

