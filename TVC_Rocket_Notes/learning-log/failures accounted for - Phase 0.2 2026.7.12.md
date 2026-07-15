(written by dylan on july 12th, 2026)


Failure 1 (saturation)
- saturation is when the gimbal reaches its limit when the math demands for more. For example, the PID controller wants the gimbal to go to 12 degrees for an adjustment, but realisitically the gimbal can only go to 5 degrees. The gimbal stays at 5 degrees while the math wants 12 degrees.

Failure 2 (integral windup)
- Integral windup occurs when there is a big error when the fix is saturated. The integral term of PID takes the integral of the total error to adjust the PID output. This is good because it usually gets rid of small imperfections caused by physical limitations (such as a fin being slightly off, slight miscentering, etc). However, when the fix is saturated, the I term taking the integral of the error will grow a lot because the error will not be accounted for quickly due to saturation. What will happen is that the I term will become very large and when the fix is no longer saturated and is trying to return to normal, the big I term will cause the PID controller to give values that overshoot. This is called integral windup.
- Fix: freeze the I term when the fix is saturated. This makes it so that the I term does not accumulate to very large numbers. when the fix is no longer saturated, the I term will continue as normal (not a reset).
- How PID works: [[PID controller - Phase 0.2 2026.7.12]]