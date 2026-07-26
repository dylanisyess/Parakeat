(written by dylan on july 12th, 2026)


Failure 1 (saturation)
- saturation is when the gimbal reaches its limit when the math demands for more. For example, the PID controller wants the gimbal to go to 12 degrees for an adjustment, but realisitically the gimbal can only go to 5 degrees. The gimbal stays at 5 degrees while the math wants 12 degrees. When the gimbal is at its maximum, it is saturated
- Controller computes δ_cmd, hardware delivers δ_act, when they are not the same = clip
- during a clip, every promise from the spliced equation (tempo, character, settling, stability proof) is void; unpredicted, not unpredictable
- δ = Kp·e + Kd·ė -> nozzle angle equation
- θ̈ = k·δ -> how rocket responds to a nozzle angle
- θ̈ = k·(**Kp·e + Kd·ė**) -> subsitution of nozzle angle eq into rocket response
- Fix: choose the gains so that error * kp < P's share of 5 degrees (Does not prevent saturation, ensures ordinary flight stays in the regime where the spliced math is true)
- Max error: ~15 degrees (google said 10-15, chose 15 to be safe)
- Give P term 3.5 degrees out of 5, other 1.5 
- kP_max = 3.5 deg / 15 deg = 0.23
- ωₙ_max = √(Kp_max · k) = √(0.23 × 137.8) ≈ 5.6 rad/s.
- We chose correction speed of 6, > 5.6, slightly exceeds budget ceiling for max error of 15 degrees, will recalculate once real rocket is built.

Failure 2 (integral windup)
- Integral windup occurs when there is a big error when the fix is saturated. The integral term of PID takes the integral of the total error to adjust the PID output. This is good because it usually gets rid of small imperfections caused by physical limitations (such as a fin being slightly off, slight miscentering, etc). However, when the fix is saturated, the I term taking the integral of the error will grow a lot because the error will not be accounted for quickly due to saturation. What will happen is that the I term will become very large and when the fix is no longer saturated and is trying to return to normal, the big I term will cause the PID controller to give values that overshoot. This is called integral windup.
- Fix: freeze the I term when the fix is saturated. This makes it so that the I term does not accumulate to very large numbers. when the fix is no longer saturated, the I term will continue as normal (not a reset).
- How PID works: [[Phase 0.2 No. 1 PID controller 2026.7.12]]