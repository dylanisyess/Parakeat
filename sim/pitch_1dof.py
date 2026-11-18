"""
1-DOF (pitch-only) TVC rocket simulation with PID attitude control.

Phase 0.2: gimbal saturation (+/-5 deg) and integrator anti-windup.
Phase 0.3: first-order servo lag between controller and clamp.

Plant:   I * theta_ddot = T * L * sin(delta) + tau_bias
State:   theta (pitch angle, rad), omega (pitch rate, rad/s)
Input:   delta (gimbal angle, rad) -- positive delta DEFINED as producing
         positive pitch torque. On real hardware this sign must be verified:
         a reversed servo turns negative feedback into divergence.

Still idealized: no sensor noise, no thrust curve.

Signal chain (Phase 0.3), default order = clamp_then_lag (firmware limit):
  delta_cmd (=delta_raw) -- raw controller output this tick
  delta_clamped          -- firmware output limit applied (+/-limit)
  delta_servo            -- servo position, first-order lag toward delta_clamped:
                            d(delta_servo)/dt = (delta_clamped - delta_servo)/tau
  delta_act              -- delivered to airframe (= delta_servo; a mechanical
                            stop clip that is a no-op in this ordering)

What a first-order lag does to damping (Phase 0.3 -- corrected, and NOT the
one-line "delay erodes damping" story a first pass suggests):
for commands slow vs tau, delta_servo ~ delta_cmd - tau*d(delta_cmd)/dt, i.e.
the delivered gimbal is the command shifted BACK in time by ~tau. With
delta_cmd = -Kp*theta - Kd*omega (theta_cmd=0) that shift produces THREE terms:
    delta ~ -Kp*theta - (Kd - tau*Kp)*omega + tau*Kd*alpha
  1) -Kp*theta                : the spring, unchanged.
  2) -(Kd - tau*Kp)*omega      : delayed P acts as NEGATIVE damping -> erosion.
  3) +tau*Kd*alpha (alpha=thddot): proportional to angular ACCEL, so it moves to
     the LHS as a REDUCED EFFECTIVE INERTIA. Lower inertia with the same gains
     RAISES both wn and zeta, partly cancelling (2).
Net, to first order in wn*tau, the two effects combine to
    zeta_eff ~ zeta + wn*tau*(zeta^2 - 1/2).
The sign flips at zeta = 1/sqrt(2) ~ 0.707: BELOW it lag erodes damping, ABOVE
it lag IMPROVES damping. Our design zeta = 0.7 sits essentially on that null --
which is the real reason the baseline barely moved (NOT "the erosion happened to
be small"). This first-order formula is good only for wn*tau << 1 (wn <~ 15 at
tau=10.6 ms); past that use exact cubic roots (see sim/servo_analysis.py).

The hard stability edge is exact, though: the plant+servo loop is 3rd order,
tau*s^3 + s^2 + 2*zeta*wn*s + wn^2 = 0, and Routh-Hurwitz gives 2*zeta*wn >
tau*wn^2, i.e. instability at wn_crit = 2*zeta/tau (~132 rad/s here). The naive
"Kd_eff = Kd - tau*Kp hits zero" argument lands on the same wn_crit by luck --
its endpoint is right but its degradation curve on the way there is wrong.
"""

from dataclasses import dataclass, field
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")   # headless: we savefig, we don't pop a window
import matplotlib.pyplot as plt

REPO_ROOT = Path(__file__).resolve().parent.parent
# Throwaway regression plots go to gitignored out/ (per CLAUDE.md). The curated
# Phase-0.2 copies already live in TVC_Rocket_Notes/figures/ and are untouched.
OUT_DIR = REPO_ROOT / "out"

# ---------------- Physical parameters (unchanged from Phase 0.1) ----------------
m = 0.8        # rocket mass, kg (only used for the inertia estimate)
length = 0.7   # rocket length, m
I = m * length**2 / 12   # slender-rod inertia about CG, kg*m^2  (~0.0327)
L = 0.3        # moment arm: CG -> gimbal pivot, m
T = 15.0       # thrust, N (constant for now; ~Estes F15 average)

k = T * L / I  # control effectiveness: rad/s^2 of ang. accel per rad of gimbal
if __name__ == "__main__":
    print(f"Inertia I = {I:.4f} kg*m^2")
    print(f"Control effectiveness k = T*L/I = {k:.1f} (rad/s^2)/rad\n")

# ---------------- Actuator limits: the ONE source of truth ----------------
# Every clamp / rail test in the repo derives from these two numbers (Phase 0.3
# validation removed the duplicated 5.0 / 1e-9 / 1e-12 / 5.0-1e-6 literals).
#   GIMBAL_LIMIT_DEG -- firmware output limit (and mechanical stop), +/- deg.
#   RAIL_FRACTION    -- "near rail" means |delta_act| >= RAIL_FRACTION * limit.
#                       Under clamp_then_lag the servo approaches the rail
#                       asymptotically, so an exact == test would read ~0.
# Firmware-clamp activity is NOT re-derived from a threshold: simulate() logs the
# exact flag the anti-windup uses (delta_raw != clip(delta_raw)) as
# hist["clamp_active"]. Use clamp_mask() / clamp_tick_count() to read it.
GIMBAL_LIMIT_DEG = 5.0
RAIL_FRACTION = 0.99

# Production plant step for Phase 0.3 analysis runs, chosen by the convergence
# study (sim/phase03_convergence.py, results/phase-0.3/convergence.json):
# dt = 1 ms / 32. It divides the 1 ms and 0.5 ms controller periods exactly.
# The Scenario default dt below is left at the Phase 0.2 value (1 ms) so 0.2
# regressions are untouched; Phase 0.3 code passes PRODUCTION_DT explicitly.
PRODUCTION_DT = 0.001 / 32


def gains_from_pole_placement(wn, zeta):
    """PD gains that place the closed-loop poles.

    Closed loop (P + D, no I, small-angle sin(delta)~delta):
        theta_dd + k*Kd*theta_d + k*Kp*theta = 0
    Match to the canonical 2nd-order form:
        theta_dd + 2*zeta*wn*theta_d + wn^2*theta = 0
    =>  Kp = wn^2 / k,   Kd = 2*zeta*wn / k

    IMPORTANT (Phase 0.2 lesson): this identity is only valid while the
    actuator is LINEAR. The moment delta_cmd hits the +/-5 deg clamp, the
    real control torque stops tracking (Kp*e + Kd*(-omega)); it flat-lines at
    T*L*sin(delta_limit). During that interval the poles above describe
    nothing that is actually happening.
    """
    Kp = wn**2 / k
    Kd = 2 * zeta * wn / k
    return Kp, Kd


# ---------------- Scenario configuration ----------------
@dataclass
class Scenario:
    """One named test case. Everything that defines a run lives here."""
    name: str
    theta0_deg: float = 10.0        # initial pitch error (the "disturbance")
    omega0_deg: float = 0.0         # initial pitch RATE, deg/s
    # Initial SERVO POSITION, deg. Default 0 = gimbal centred at t=0, which is
    # every prior scenario's behaviour. Needed only to carry the full state
    # (theta, omega, delta_servo) from one run into the next -- e.g. the
    # up-then-down hysteresis sweep, where restarting the servo at centre would
    # inject a spurious transient and fake a direction dependence.
    delta_servo0_deg: float = 0.0
    theta_cmd_deg: float = 0.0      # commanded (target) pitch
    wn: float = 6.0                 # design natural frequency, rad/s
    zeta: float = 0.7               # design damping ratio
    Ki: float = 0.0                 # integral gain (0 => pure PD)
    bias_torque: float = 0.0        # constant disturbance torque, N*m
    gimbal_limit_deg: float = GIMBAL_LIMIT_DEG   # hard actuator limit, +/- deg
    # Servo time constant, s. 0.0106 s = 1/(2*pi*15 Hz): a hobby servo's small-
    # signal bandwidth. tau_servo=0 bypasses the lag entirely and reproduces the
    # Phase 0.2 behavior bit-for-bit (the 0.2 scenario library pins it to 0).
    tau_servo: float = 0.0106
    # Where the +/-5 deg limit sits relative to the servo lag:
    #   "clamp_then_lag" (DEFAULT) -- firmware clamps the command, then the servo
    #       lags toward the already-clamped target. The servo state can never
    #       exceed the rail, so there is NO windup hiding in the servo. This is
    #       the faithful model of a software output limit and what we fly.
    #   "lag_then_clamp" -- servo lags the raw command and a MECHANICAL stop
    #       clips the servo output. The servo state itself winds up past the rail
    #       and must unwind before the gimbal leaves the stop: a second, hidden
    #       integrator. Provided for comparison only.
    servo_order: str = "clamp_then_lag"
    antiwindup: str = "none"        # "none" | "conditional" | "back_calc"
    Tt: float = 0.1                 # back-calc tracking time constant, s
    t_end: float = 3.0
    dt: float = 0.001               # PLANT integration step, s (dt_plant)
    # Controller period, s (ZOH). 0.0 => run the controller every plant step
    # (dt_ctrl = dt_plant), which is the Phase 0.2 behavior. Set > dt to model a
    # finite control rate; the extra delay is ~dt_ctrl/2 (see Phase 0.3 notes).
    dt_ctrl: float = 0.0


def simulate(scn: Scenario):
    """Integrate the closed loop for one Scenario.

    Returns a dict of history arrays so plotting/diagnostics stay decoupled
    from the loop. Integrator: semi-implicit Euler (advance omega, then theta).

    LOGGING / TIMESTAMP CONVENTION (Phase 0.3 validation fix; dynamics unchanged)
    Step i advances the state from t_i = i*dt to t_{i+1} = (i+1)*dt.
      * State arrays (theta, omega, delta_servo, delta_act, i_term) hold the
        POST-step value and are stamped hist["t"][i] = t_{i+1}.  (Before the fix
        they were stamped t_i -- one dt early.)
      * Command arrays (delta_cmd, delta_clamped, clamp_active) hold the value
        that is HELD over [t_i, t_{i+1}) and are stamped hist["t_cmd"][i] = t_i.
      * The initial state at t = 0 is in hist["x0"] (it is not in the arrays).
      * hist["ctrl_tick"][i] is True on the steps where the controller ran
        (t_i is a controller sample instant); hist["meta"] records dt, the
        effective controller period and decimation actually used.
    Metrics and fits (metrics(), recoverable_envelope.classify, lc_tools fits
    in the Phase 0.3 analyses) are read at CONTROLLER SAMPLE INSTANTS via
    controller_samples(), initial state included.

    Integral convention (Phase 0.2): we accumulate the integral *term already
    multiplied by Ki* (units: rad of gimbal), not the bare integral of error.
    This is algebraically identical to the old `Ki * (sum e*dt)` when Ki is
    constant, but it makes the anti-windup terms below dimensionally clean --
    everything the anti-windup logic touches is in radians of gimbal.
    """
    Kp, Kd = gains_from_pole_placement(scn.wn, scn.zeta)
    lim = np.deg2rad(scn.gimbal_limit_deg)
    dt = scn.dt                          # plant step

    # Control-rate decimation: run the controller once every `decim` plant steps
    # and hold its output (zero-order hold) in between. decim=1 (dt_ctrl<=dt) is
    # the Phase 0.2 behavior: controller every plant step.
    dt_ctrl = scn.dt_ctrl if scn.dt_ctrl > 0.0 else dt
    ratio = dt_ctrl / dt
    decim = max(1, int(round(ratio)))
    # Controller updates must land exactly on plant-substep boundaries. Before
    # the validation fix a non-integer ratio was silently snapped, so the
    # controller period actually simulated could differ from the one requested.
    if abs(ratio - decim) > 1e-9 * max(1.0, ratio):
        raise ValueError(
            f"dt_ctrl={dt_ctrl!r} s is not an integer multiple of dt={dt!r} s "
            f"(ratio {ratio!r}); choose dt = dt_ctrl / N.")
    dt_ctrl = decim * dt                 # == requested period to ~1e-9 relative

    # Accuracy guard (Phase 0.3): the plant integrator and loop phase need the
    # step small vs the servo pole. Enforce dt_plant <= tau/10 and expose margin.
    if scn.tau_servo > 0.0 and dt > scn.tau_servo / 10.0 + 1e-15:
        raise ValueError(
            f"dt_plant={dt*1e3:.3f} ms violates dt<=tau/10={scn.tau_servo*1e2:.3f} ms "
            f"(tau={scn.tau_servo*1e3:.3f} ms). Reduce dt.")

    # Step count. int() alone truncated float ratios like 115199.99999999999
    # (t_end=3 s, dt=1/38400 s) and silently dropped the last step.
    n_float = scn.t_end / dt
    n = int(round(n_float)) if abs(n_float - round(n_float)) < 1e-9 * max(1.0, n_float) \
        else int(n_float)
    hist = {key: np.zeros(n) for key in
            ("t", "t_cmd", "theta", "omega", "delta_cmd", "delta_clamped",
             "delta_servo", "delta_act", "i_term")}
    hist["clamp_active"] = np.zeros(n, dtype=bool)
    hist["ctrl_tick"] = np.zeros(n, dtype=bool)
    hist["x0"] = dict(theta=np.deg2rad(scn.theta0_deg), omega=np.deg2rad(scn.omega0_deg),
                      delta_servo=np.deg2rad(scn.delta_servo0_deg), i_term=0.0)
    hist["meta"] = dict(dt=dt, dt_ctrl=dt_ctrl, decim=decim, n_steps=n,
                        t_end=n * dt, theta_ref=np.deg2rad(scn.theta_cmd_deg), limit=lim)

    theta = np.deg2rad(scn.theta0_deg)
    omega = np.deg2rad(scn.omega0_deg)
    theta_cmd = np.deg2rad(scn.theta_cmd_deg)
    i_term = 0.0        # integral contribution to gimbal, rad (Ki folded in)
    delta_servo = np.deg2rad(scn.delta_servo0_deg)   # servo POSITION, rad
    delta_raw = 0.0     # last controller output (held between control ticks)
    delta_clamped = 0.0 # firmware-clamped command (held between control ticks)
    saturated = False

    # Exact zero-order-hold discretization of d(ds)/dt = (target - ds)/tau over
    # one PLANT step: ds += (1 - exp(-dt/tau)) * (target - ds). Exact for any dt
    # (never overshoots), so the dt<=tau/10 guard above is about the plant/loop,
    # not the servo.
    if scn.tau_servo > 0.0:
        servo_alpha = 1.0 - np.exp(-dt / scn.tau_servo)

    for i in range(n):
        # ===== Controller (PID), at the control rate; held (ZOH) otherwise =====
        if i % decim == 0:
            e = theta_cmd - theta
            # Derivative feedback from MEASURED rate omega, never d/dt of theta.
            # d(e)/dt = -omega because theta_cmd is constant here.
            delta_raw = Kp * e + i_term + Kd * (-omega)

            # Firmware output limit: this is the ONE saturation the anti-windup
            # keys off. It is a property of the COMMAND vs the limit, independent
            # of the servo -- so with lag it does not false-trigger on the servo
            # merely travelling (delta_act != delta_raw on every ordinary tick).
            delta_clamped = np.clip(delta_raw, -lim, lim)
            saturated = delta_raw != delta_clamped

            # ----- Integrator update (anti-windup lives here) -----
            if scn.antiwindup == "none":
                i_term += scn.Ki * e * dt_ctrl

            elif scn.antiwindup == "conditional":
                # Freeze the integrator only when saturated AND integrating would
                # push the COMMAND deeper into the same rail (sign(e)==sign(raw)).
                pushing_deeper = saturated and (np.sign(e) == np.sign(delta_raw))
                if not pushing_deeper:
                    i_term += scn.Ki * e * dt_ctrl

            elif scn.antiwindup == "back_calc":
                # Bleed toward the value that keeps the command at the limit, at
                # rate (delta_clamped - delta_raw)/Tt. Keyed on the FIRMWARE CLAMP
                # (clamped - raw), NOT on delta_act: with lag, delta_act != raw on
                # every ordinary transient, so bleeding on delta_act would drain
                # the integrator continuously with nothing actually saturated.
                i_term += (scn.Ki * e + (delta_clamped - delta_raw) / scn.Tt) * dt_ctrl

            else:
                raise ValueError(f"unknown antiwindup mode: {scn.antiwindup!r}")

        # ===== Servo lag =====
        # clamp_then_lag (default): servo chases the already-clamped command, so
        # its state never exceeds the rail (no hidden windup). lag_then_clamp:
        # servo chases the raw command and a mechanical stop clips its output.
        target = delta_clamped if scn.servo_order == "clamp_then_lag" else delta_raw
        if scn.tau_servo > 0.0:
            delta_servo += servo_alpha * (target - delta_servo)
        else:
            delta_servo = target
        delta_act = np.clip(delta_servo, -lim, lim)   # mechanical stop (no-op for clamp_then_lag)

        # ===== Plant dynamics (uses the DELIVERED gimbal) =====
        torque = T * L * np.sin(delta_act) + scn.bias_torque
        alpha = torque / I

        # Semi-implicit Euler: update rate, then angle.
        omega += alpha * dt
        theta += omega * dt

        hist["t"][i] = (i + 1) * dt               # time of the POST-step state
        hist["t_cmd"][i] = i * dt                 # start of this command's hold
        hist["theta"][i] = theta
        hist["omega"][i] = omega
        hist["delta_cmd"][i] = delta_raw          # raw controller output (pre-clamp)
        hist["delta_clamped"][i] = delta_clamped
        hist["clamp_active"][i] = saturated       # exact firmware-clamp flag (held)
        hist["ctrl_tick"][i] = (i % decim == 0)
        hist["delta_servo"][i] = delta_servo
        hist["delta_act"][i] = delta_act
        hist["i_term"][i] = i_term

    return hist


def clamp_mask(h):
    """Per-plant-step firmware-clamp flag, exactly as the anti-windup saw it."""
    return h["clamp_active"]


def clamp_tick_count(h):
    """Number of CONTROLLER TICKS on which the firmware clamp was active.
    A 'linear' (unclipped) run is one where this is exactly 0."""
    return int(np.count_nonzero(h["clamp_active"] & h["ctrl_tick"]))


def rail_mask(scn: Scenario, h):
    """|delta_act| >= RAIL_FRACTION * limit, per plant step (end-of-step value)."""
    return np.abs(h["delta_act"]) >= RAIL_FRACTION * np.deg2rad(scn.gimbal_limit_deg)


def state_series(h, key="theta"):
    """(t, x) at every PLANT SUBSTEP, initial state prepended at t = 0.
    For plotting. Metrics and fits use controller_samples() instead."""
    x0 = h["x0"][key] if key in h["x0"] else h[key][0]
    return (np.concatenate([[0.0], h["t"]]), np.concatenate([[x0], h[key]]))


def controller_samples(h, key="theta"):
    """(t_k, x_k) at the CONTROLLER SAMPLE INSTANTS t_k = k*Tc, k = 0, 1, ...

    THE Phase 0.3 measurement convention: every metric and every fit is read
    here. These are the instants at which the controller measures the state,
    i.e. what flight software would log, and the instants at which the exact
    sampled-data prediction x_{k+1} = Phi x_k is defined, so sim and analysis
    are compared sample for sample. (Fitting the oversampled substep stream
    instead was shown to be ill-conditioned for Prony -- condition number
    ~4e11 at dt = Tc/32 -- and to converge to the wrong damping.)
    State keys: the k = 0 sample is the initial state, sample k >= 1 is the
    post-step state of the step that ends at t_k. Command keys (delta_cmd,
    delta_clamped, clamp_active): the command computed AT t_k, held until t_{k+1}.
    """
    N = h["meta"]["decim"]
    Tc = h["meta"]["dt_ctrl"]
    if key in ("delta_cmd", "delta_clamped", "clamp_active"):
        x = h[key][::N]
        return np.arange(len(x)) * Tc, x
    post = h[key][N - 1::N]
    if key in h["x0"]:
        x0 = h["x0"][key]
    elif key == "delta_act":
        x0 = np.clip(h["x0"]["delta_servo"], -h["meta"]["limit"], h["meta"]["limit"])
    else:
        raise KeyError(f"no initial value recorded for {key!r}")
    x = np.concatenate([[x0], post])
    return np.arange(len(x)) * Tc, x


METRIC_CONVENTION = (
    "Metrics and fits are read at CONTROLLER SAMPLE INSTANTS t_k = k*Tc (initial "
    "state included at k = 0); durations are tick counts x Tc. Error e = theta - "
    "theta_ref. Overshoot is the largest excursion of e past zero in the direction "
    "opposite to e0 = e(t_event), in degrees and as a fraction of |e0| (= step size "
    "for a step from rest at the old target; = initial offset for a zero-target IC "
    "run). Settling is the last exit from the band |e| <= band (linearly "
    "interpolated between samples), measured from t_event; None if |e| is outside "
    "the band at the final sample.")


def metrics(scn: Scenario, h, band_deg=0.5, band_rel=None, t_event=0.0):
    """Scalar diagnostics for one run. Shared by summarize() and the sweeps.

    Everything is TARGET-RELATIVE: e(t) = theta(t) - theta_ref, theta_ref =
    scn.theta_cmd_deg. (Before the Phase 0.3 validation fix both overshoot and
    settling were measured relative to theta = 0, which is wrong for any
    nonzero target.) See METRIC_CONVENTION for the timestamp convention.

    Two kinds of run share one definition:
      * step response  -- start at rest at 0, theta_ref != 0: e0 = -step, so
        |e0| is the STEP SIZE;
      * zero-target IC / disturbance run -- theta_ref = 0, theta0 != 0: |e0| is
        the INITIAL OFFSET.
    overshoot_deg  = max(0, max_t[-sign(e0) * e(t)])   (0 if e never crosses 0)
    overshoot_frac = overshoot_deg / |e0|              (None if e0 == 0)
    Settling band: |e| <= band_deg, or band_rel*|e0| if band_rel is given.
    t_settle is measured from t_event (all current scenarios apply their IC,
    command and bias at t = 0, so t_event = 0; it is a parameter so a later
    mid-run step/disturbance cannot silently be timed from t = 0).
    t_settle is None (and settled False) when |e| is outside the band at the
    final sample: "not settled within the run", never a fabricated time.

    Two distinct saturation measures (they differ once the servo lags):
      clip_time -- seconds the CONTROLLER asked for more than the limit (the
                   firmware clamp was active, read from the exact logged flag).
                   This drives windup and is what the anti-windup keys off.
      rail_time -- seconds the AIRFRAME felt the gimbal near the stop
                   (|delta_act| >= RAIL_FRACTION * limit). With clamp_then_lag the
                   servo reaches the rail LATE and leaves it late.
    """
    Tc = h["meta"]["dt_ctrl"]
    t_k, th = controller_samples(h, "theta")
    _, cmd = controller_samples(h, "delta_cmd")
    _, clipped = controller_samples(h, "clamp_active")
    _, act = controller_samples(h, "delta_act")
    railed = np.abs(act) >= RAIL_FRACTION * np.deg2rad(scn.gimbal_limit_deg)

    th_deg = np.rad2deg(th)
    e = th_deg - scn.theta_cmd_deg
    out = error_metrics(t_k, e, band_deg=band_deg, band_rel=band_rel, t_event=t_event)
    out.update({
        "peak_cmd": float(np.rad2deg(np.abs(cmd).max())),
        "peak_theta": float(np.abs(th_deg).max()),      # |theta| incl. initial state
        "clip_frac": float(clipped.mean()),             # fraction of controller ticks
        "clip_ticks": int(clipped.sum()),
        "t_first_clip": float(t_k[np.argmax(clipped)]) if clipped.any() else None,
        "clip_time": float(clipped.sum() * Tc),
        "rail_time": float(railed.sum() * Tc),          # ticks at which servo was near rail
        "Tc": Tc,
        "dt": h["meta"]["dt"],
    })
    return out


def error_metrics(t, e, band_deg=0.5, band_rel=None, t_event=0.0):
    """Overshoot / settling of an error trace e(t) (any unit, consistently).

    The single implementation behind metrics(); also applied to the EXACT
    sampled-data trajectory in phase03_convergence.py so the simulator and the
    analytic prediction are scored by literally the same code. Definitions are
    in metrics() and METRIC_CONVENTION.
    """
    t = np.asarray(t, float)
    e = np.asarray(e, float)
    after = t >= t_event - 1e-12
    e_a, t_a = e[after], t[after]
    e0 = float(e_a[0])
    if e0 != 0.0:
        s = np.sign(e0)
        overshoot = max(0.0, float((-s * e_a).max()))
        overshoot_frac = overshoot / abs(e0)
    else:                                       # pure rate/bias disturbance
        overshoot, overshoot_frac = None, None

    band = band_deg if band_rel is None else band_rel * abs(e0)
    ae = np.abs(e_a)
    out_idx = np.flatnonzero(ae > band)
    if len(out_idx) == 0:
        t_settle, settled = 0.0, True
    elif out_idx[-1] == len(ae) - 1:
        t_settle, settled = None, False         # outside the band at the end
    else:
        j = out_idx[-1]                         # last outside; j+1 is inside
        frac = (ae[j] - band) / (ae[j] - ae[j + 1])
        t_settle, settled = float(t_a[j] + frac * (t_a[j + 1] - t_a[j]) - t_event), True
    return {
        "e0": e0,
        "peak_err": float(np.abs(e).max()),             # |theta - theta_ref|
        "overshoot": overshoot,                         # past target, >= 0
        "overshoot_frac": overshoot_frac,               # / |e0|
        "settle_band_deg": float(band),
        "t_settle": t_settle,                           # s after t_event, or None
        "settled": settled,
    }


def summarize(scn: Scenario, h):
    """One-line diagnostic: clipping, overshoot past target, and settling."""
    m = metrics(scn, h)
    if m["t_first_clip"] is not None:
        clip_str = (f"CLIPS at t={m['t_first_clip']:.3f}s "
                    f"({100.0*m['clip_frac']:.0f}% of run)")
    else:
        clip_str = "no clipping"
    print(f"  [{scn.name}]")
    print(f"     peak cmd = {m['peak_cmd']:5.2f} deg | {clip_str}")
    ov = "n/a" if m["overshoot"] is None else f"{m['overshoot']:.2f} deg"
    st = (f"settled (|e|<{m['settle_band_deg']:.2g}) at {m['t_settle']:.3f}s"
          if m["settled"] else "NOT settled within the run")
    print(f"     overshoot past target = {ov} | {st}")
    if scn.tau_servo > 0.0:
        print(f"     firmware clamp active {m['clip_time']*1e3:.0f} ms | "
              f"gimbal at rail {m['rail_time']*1e3:.0f} ms")


# ---------------- Scenario library ----------------
# NOTE (Phase 0.3): tau_servo now DEFAULTS to 10.6 ms. Every Phase-0.2 scenario
# below pins tau_servo=0.0 -- they ARE the no-lag reference, and the regression
# guards in __main__ depend on them reproducing the 0.2 numbers exactly.

# Group A: does the +/-5 deg clamp matter? Provoke it.
BASELINE_PD_10 = Scenario(
    name="PD baseline, theta0=10 (regression)",
    theta0_deg=10.0, Ki=0.0, tau_servo=0.0)          # peak cmd 2.61 deg -> never clips
PD_30 = Scenario(
    name="PD, theta0=30 (saturates)",
    theta0_deg=30.0, Ki=0.0, tau_servo=0.0)          # peak cmd 7.84 deg -> clips
HIGHGAIN_10 = Scenario(
    name="High-gain wn=12, theta0=10 (saturates)",
    theta0_deg=10.0, wn=12.0, Ki=0.0, tau_servo=0.0) # peak cmd 10.45 deg -> clips hard

# Group B: integrator windup vs anti-windup.
# theta0=30 saturates the actuator on the way down, and a 0.2 N*m bias means
# the integrator has real work to do (steady-state delta ~ -2.55 deg). Without
# anti-windup it over-integrates during the saturated approach and overshoots.
WINDUP_NONE = Scenario(
    name="PID+bias, theta0=30, NO anti-windup",
    theta0_deg=30.0, Ki=0.3, bias_torque=0.2, antiwindup="none", t_end=5.0,
    tau_servo=0.0)
WINDUP_COND = Scenario(
    name="PID+bias, theta0=30, conditional anti-windup",
    theta0_deg=30.0, Ki=0.3, bias_torque=0.2, antiwindup="conditional", t_end=5.0,
    tau_servo=0.0)
WINDUP_BACKCALC = Scenario(
    name="PID+bias, theta0=30, back-calculation anti-windup",
    theta0_deg=30.0, Ki=0.3, bias_torque=0.2, antiwindup="back_calc", t_end=5.0,
    tau_servo=0.0)

# Windup severity scales with how LONG the actuator stays pinned. At theta0=30
# it saturates for only ~150 ms, so the excess overshoot is a modest ~1 deg.
# Push theta0 to 60 (saturated far longer) and the same mechanism becomes
# dangerous -- this is where anti-windup stops being cosmetic.
WINDUP_BAD_NONE = Scenario(
    name="PID+bias, theta0=60, NO anti-windup",
    theta0_deg=60.0, Ki=0.3, bias_torque=0.2, antiwindup="none", t_end=6.0,
    tau_servo=0.0)
WINDUP_BAD_COND = Scenario(
    name="PID+bias, theta0=60, conditional anti-windup",
    theta0_deg=60.0, Ki=0.3, bias_torque=0.2, antiwindup="conditional", t_end=6.0,
    tau_servo=0.0)


# ---------------- Plot helpers ----------------
def _mark_limit(ax, lim):
    for s in (+lim, -lim):
        ax.axhline(s, color="r", lw=0.8, ls="--", alpha=0.6)


def plot_saturation(scns, hists, path):
    """Group A: theta on top; commanded (dashed) vs delivered (solid) gimbal below."""
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8), sharex=True)
    colors = plt.cm.viridis(np.linspace(0.15, 0.8, len(scns)))
    for scn, h, c in zip(scns, hists, colors):
        ax1.plot(h["t"], np.rad2deg(h["theta"]), color=c, lw=1.7, label=scn.name)
        ax2.plot(h["t"], np.rad2deg(h["delta_cmd"]), color=c, lw=1.0, ls="--")
        ax2.plot(h["t"], np.rad2deg(h["delta_act"]), color=c, lw=1.8)

    ax1.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax1.set_ylabel("Pitch angle  theta  (deg)")
    ax1.set_title("Gimbal saturation: commanded (dashed) vs delivered (solid)")
    ax1.legend(fontsize=9)
    ax1.grid(alpha=0.3)

    ax2.axhline(0, color="k", lw=0.6, alpha=0.5)
    lim = scns[0].gimbal_limit_deg
    _mark_limit(ax2, lim)
    ax2.text(ax2.get_xlim()[1]*0.55, lim + 0.3, f"+/-{lim:g} deg gimbal limit (enforced)",
             color="r", fontsize=8)
    ax2.set_ylabel("Gimbal  delta  (deg)")
    ax2.set_xlabel("Time (s)")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    print(f"  saved {path}")


def plot_windup(scns, hists, path, title):
    """Group B: theta / gimbal / integrator term, before vs after anti-windup."""
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    colors = ["#c0392b", "#2471a3", "#1e8449"]
    for scn, h, c in zip(scns, hists, colors):
        ax1.plot(h["t"], np.rad2deg(h["theta"]), color=c, lw=1.7, label=scn.name)
        ax2.plot(h["t"], np.rad2deg(h["delta_cmd"]), color=c, lw=1.0, ls="--")
        ax2.plot(h["t"], np.rad2deg(h["delta_act"]), color=c, lw=1.8)
        ax3.plot(h["t"], np.rad2deg(h["i_term"]), color=c, lw=1.6)

    ax1.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax1.set_ylabel("Pitch  theta  (deg)")
    ax1.set_title(title)
    ax1.legend(fontsize=9)
    ax1.grid(alpha=0.3)

    ax2.axhline(0, color="k", lw=0.6, alpha=0.5)
    _mark_limit(ax2, scns[0].gimbal_limit_deg)
    ax2.set_ylabel("Gimbal  delta  (deg)\ncmd dashed / act solid")
    ax2.grid(alpha=0.3)

    ax3.axhline(0, color="k", lw=0.6, alpha=0.5)
    ax3.set_ylabel("Integrator term\n(deg of gimbal)")
    ax3.set_xlabel("Time (s)")
    ax3.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    print(f"  saved {path}")


# ---------------- Run everything ----------------
if __name__ == "__main__":
    OUT_DIR.mkdir(exist_ok=True)
    print("=== Group A: does the +/-5 deg clamp matter? ===")
    groupA = [BASELINE_PD_10, PD_30, HIGHGAIN_10]
    histsA = [simulate(s) for s in groupA]
    for s, h in zip(groupA, histsA):
        summarize(s, h)
    plot_saturation(groupA, histsA, OUT_DIR / "phase02_saturation.png")

    # --- Regression guard: the theta0=10 PD baseline must be untouched. ---
    hb = histsA[0]
    peak_cmd_deg = np.rad2deg(np.abs(hb["delta_cmd"]).max())
    assert np.allclose(hb["delta_cmd"], hb["delta_act"]), \
        "REGRESSION: baseline should never saturate"
    assert abs(peak_cmd_deg - 2.6133) < 1e-3, \
        f"REGRESSION: baseline peak cmd changed ({peak_cmd_deg:.4f} deg)"
    assert abs(np.rad2deg(hb["theta"][-1])) < 1e-3, \
        "REGRESSION: baseline should settle to ~0"
    print("  [regression OK] baseline theta0=10 PD result unchanged\n")

    print("=== Group B: integrator windup vs anti-windup (theta0=30, as requested) ===")
    groupB = [WINDUP_NONE, WINDUP_COND, WINDUP_BACKCALC]
    histsB = [simulate(s) for s in groupB]
    for s, h in zip(groupB, histsB):
        summarize(s, h)
    plot_windup(groupB, histsB, OUT_DIR / "phase02_windup.png",
                "Integrator windup vs anti-windup (theta0=30, +0.2 N*m bias, Ki=0.3)")

    print("\n=== Group B': same mechanism, theta0=60 (windup turns dangerous) ===")
    groupBb = [WINDUP_BAD_NONE, WINDUP_BAD_COND]
    histsBb = [simulate(s) for s in groupBb]
    for s, h in zip(groupBb, histsBb):
        summarize(s, h)
    plot_windup(groupBb, histsBb, OUT_DIR / "phase02_windup_severe.png",
                "Windup turns dangerous (theta0=60, +0.2 N*m bias, Ki=0.3)")
    print("\nDone.")
