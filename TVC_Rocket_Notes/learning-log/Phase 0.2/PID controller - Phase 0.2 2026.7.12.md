
This is previous knowledge, but writing this down to review everything, make sure I understand every concept, and as a script for videos to teach others and documentation

What is a PID controller?
- A PID controller is often used in a closed loop
- A closed loop is where you take the output in order to calculate the input 
- A PID controller uses three terms - P, I, and D
- it takes the output it calculates what each term should be and adds it together to create the new input
- the output is usually the error in something (in this project, we are looking at the angle the rocket is from being straight up)
- the input is something to fix the output (in this project, the gimbal rocket engine, which redirects thrust to change the pitch, yaw, and roll during flight)


P term:
- this takes a **P**roportional value to the output 
- This calculates how much the input should turn in order to adjust for the error
- For example: the rocket is 3 degrees away from being straight up, so the gimbal should be turned 1 degree in the direction that adjusts for that.
- You tune a kP value in order to see how much you should adjust for the error
- kP * error = P
- too high = violent, unstable, amplifies small errors.

I term:
- This takes the **i**ntegral of the total output to calculate a value
- This helps notice smaller, constant errors as the integral term would accumulate due to those
- ki * ∑ (error * dt) = i
- or often calculated as i = iprevious + (ki * error * dt)
- too high = overshoots

D term:
- This takes the **d**erivative of the output to calculate a value
- The D term acts as a dampener and reduces oscillations and overshooting
- kD * (de/dt) = D
- too high = jittery/high frequency vibrations

dt = change in time
de = change in error
kP, kI, kD are values (gains) that you tune/change to control how aggresively the controller responds to error

Tuning (usually):
1. set kI and kD to zero
2. turn kP up until it oscillates around the goal
3. turn kP down to about 50% and turn ki up slightly at a time until it reaches the goal
4. turn kD up until oscillations are removed and reaches target smoothly with no overshooting