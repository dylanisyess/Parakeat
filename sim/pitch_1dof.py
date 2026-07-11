"""
Minimal 1-DOF (pitch-only) TVC rocket simulation with PID attitude control.

Plant:   I * theta_ddot = T * L * sin(delta)   (linearized: sin(delta) ~ delta)
State:   theta (pitch angle, rad), omega (pitch rate, rad/s)
Input:   delta (gimbal angle, rad) -- positive delta DEFINED as producing
         positive torque. On real hardware this sign must be verified!

No sensor noise, no servo dynamics, no gimbal limits, no thrust curve.
This exists purely to prove the dynamics + PID loop are correct.
"""

import numpy as np
import matplotlib.pyplot as plt

# ---------------- Physical parameters ----------------
m = 0.8        # rocket mass, kg (only used for the inertia estimate)
length = 0.7   # rocket length, m
I = m * length**2 / 12   # slender-rod inertia about CG, kg*m^2  (~0.033)
L = 0.3        # moment arm: CG -> gimbal pivot, m
T = 15.0       # thrust, N (constant for now; ~Estes F15 average)

k = T * L / I  # control effectiveness: rad/s^2 of ang. accel per rad of gimbal
print(f"Inertia I = {I:.4f} kg*m^2")
print(f"Control effectiveness k = T*L/I = {k:.1f} (rad/s^2)/rad")

# ---------------- PID gains via pole placement ----------------
# Closed loop (P + D, ignoring I-term):  theta_dd + k*Kd*theta_d + k*Kp*theta = 0
# Match to: theta_dd + 2*zeta*wn*theta_d + wn^2*theta = 0
wn   = 6.0     # natural frequency, rad/s  (how fast it corrects)
zeta = 0.7     # damping ratio             (0.7 ~ fast, small overshoot)

Kp = wn**2 / k
Kd = 2 * zeta * wn / k
Ki = 0.3       # small integral gain; only matters vs. constant bias torque
print(f"Gains: Kp = {Kp:.4f}, Kd = {Kd:.4f}, Ki = {Ki:.4f}")

# ---------------- Simulation ----------------
def simulate(Kp, Ki, Kd, theta0_deg=10.0, theta_cmd_deg=0.0,
             bias_torque=0.0, t_end=3.0, dt=0.001):
    """Simulate the closed loop. Returns time, theta, delta histories.

    bias_torque: constant disturbance torque (N*m), e.g. crooked motor mount.
    """
    n = int(t_end / dt)
    t_hist     = np.zeros(n)
    theta_hist = np.zeros(n)
    delta_hist = np.zeros(n)

    theta = np.deg2rad(theta0_deg)   # initial pitch error (the "disturbance")
    omega = 0.0                      # initial pitch rate
    theta_cmd = np.deg2rad(theta_cmd_deg)
    integral = 0.0

    for i in range(n):
        # ----- Controller (PID) -----
        e = theta_cmd - theta
        integral += e * dt
        # derivative of error = -omega (since theta_cmd is constant)
        delta = Kp * e + Ki * integral + Kd * (-omega)

        # ----- Plant dynamics -----
        torque = T * L * np.sin(delta) + bias_torque
        alpha = torque / I           # angular acceleration

        # Semi-implicit Euler integration (update rate, then angle)
        omega += alpha * dt
        theta += omega * dt

        t_hist[i], theta_hist[i], delta_hist[i] = i * dt, theta, delta

    return t_hist, theta_hist, delta_hist


# ---------------- Three runs to show what each term does ----------------
runs = {
    "P only  (undamped oscillation)":      simulate(Kp, 0.0, 0.0),
    "PD  (damped, settles)":               simulate(Kp, 0.0, Kd),
    "PID + 0.2 N*m bias torque":           simulate(Kp, Ki,  Kd, bias_torque=0.2),
}
# For comparison: PD alone against the same bias torque (shows steady-state error)
runs["PD + 0.2 N*m bias (steady-state error)"] = simulate(Kp, 0.0, Kd, bias_torque=0.2)

# ---------------- Plot ----------------
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8), sharex=True)

for label, (t, th, de) in runs.items():
    ax1.plot(t, np.rad2deg(th), label=label, linewidth=1.6)
    ax2.plot(t, np.rad2deg(de), linewidth=1.2)

ax1.axhline(0, color="k", linewidth=0.6, alpha=0.5)
ax1.set_ylabel("Pitch angle  θ  (deg)")
ax1.set_title("1-DOF TVC pitch control: recovery from 10° initial disturbance")
ax1.legend(fontsize=9)
ax1.grid(alpha=0.3)

ax2.axhline(0, color="k", linewidth=0.6, alpha=0.5)
ax2.axhline( 5, color="r", linewidth=0.8, linestyle="--", alpha=0.6)
ax2.axhline(-5, color="r", linewidth=0.8, linestyle="--", alpha=0.6)
ax2.text(2.55, 5.4, "±5° real gimbal limit (not enforced yet)",
         color="r", fontsize=8)
ax2.set_ylabel("Gimbal command  δ  (deg)")
ax2.set_xlabel("Time (s)")
ax2.grid(alpha=0.3)

plt.tight_layout()
plt.savefig("tvc_pitch_response.png", dpi=150)
plt.show()
print("Saved plot.")

# Quick numeric sanity checks
t, th, de = runs["PD  (damped, settles)"]
print(f"PD run: final pitch = {np.rad2deg(th[-1]):.3f} deg, "
      f"peak gimbal = {np.rad2deg(np.abs(de).max()):.2f} deg")
t, th, de = runs["PD + 0.2 N*m bias (steady-state error)"]
print(f"PD+bias: steady-state pitch error = {np.rad2deg(th[-1]):.3f} deg")
t, th, de = runs["PID + 0.2 N*m bias torque"]
print(f"PID+bias: final pitch = {np.rad2deg(th[-1]):.3f} deg")
