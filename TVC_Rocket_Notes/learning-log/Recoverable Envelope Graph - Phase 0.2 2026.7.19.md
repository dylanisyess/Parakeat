

![[Pasted image 20260719114210.png]]

Initial pitch rate: positive is rotating away away vertical, negative is rotating back to vertical

This helps us explain the asymmetry between the top right corner and bottom right corner. At an initial pitch angle from 30 degrees to 45 degrees, if the initial pitch rate is negative, the rocket can recover. But if the initial pitch rate is positive, the rocket cannot recover as easily because it has momentum moving away from vertical. The rocket has a fixed maximum angular acceleration, which is when the gimbal is fully saturated  ([[failures accounted for - Phase 0.2 2026.7.12]]). Near the boundary, recovery requires the gimbal pinned at its limit, so the edge is set by α_max. This means that the rocket cannot recover if it has enough positive initial pitch rate and initial pitch angle because it does not have the angular acceleration to adjust (cannot brake in time). The diagonal edge shows that it is a combination of the initial pitch angle and pitch rate that decides if the rocket is recoverable

If this was confusing, think of a car driving towards a cliff. The distance from the cliff would be the initial pitch angle, and the speed it is going at would be the initial pitch rate. The car has fixed brakes, so if it is going at a high enough speed towards the cliff (positive pitch rate) and a small distance away from the cliff, is will be unrecoverable. However, if it is the same small distance away but not moving or moving in reverse (pitch rate <= 0), it will be recoverable as it is not driving towards the cliff.