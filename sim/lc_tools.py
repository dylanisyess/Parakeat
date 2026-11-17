"""
Phase 0.3 -- measurement tooling for the nonlinear-behaviour block.

These are the Section-1 deliverables: everything downstream (onset bisection,
amplitude sweeps, limit-cycle tests) is built on them, and none of them is
allowed to guess. The rules they encode:

  * DIVERGENCE IS A SIGN, NOT A MAGNITUDE. `envelope_fit` fits ln|peak| vs t
    and returns the growth rate sigma (1/s). sigma > 0 grows, sigma ~ 0 is
    sustained, sigma < 0 decays. A magnitude tripwire ("|theta| > 30 deg =>
    diverged") cannot separate a slow divergence from a large-but-decaying
    transient; the sign of sigma can. It also cannot see a *settled* oscillation
    at all, which is the thing we are hunting.

  * NEVER FABRICATE. Too few peaks => NaN plus a `reason` string, never a
    number. Every fit carries R^2, a residual RMS and a standard error so a bad
    fit is visible instead of silently propagating.

  * MEASURE THE FREQUENCY, DON'T ASSUME IT. `osc_frequency` returns the actual
    oscillation frequency from same-sign peak spacing AND from an FFT peak.
    Above the stability boundary omega and wn need not coincide, and in this
    system they very much do not.

Sign convention reminder: theta is stored in RADIANS inside simulate(); every
helper here is unit-agnostic (it only ever takes ratios and logs of the signal),
so feed it whichever unit you intend to report, consistently.
"""

from dataclasses import dataclass, field
import numpy as np

# --------------------------------------------------------------------------
# Fit status (Phase 0.3 validation). Every fit below exposes .status, one of
#   OK            -- the fit ran and every reported number is finite;
#   INDETERMINATE -- the fit failed, was ill-conditioned, or produced NaN/inf.
# INDETERMINATE is NEVER a stability verdict. In particular it must not be read
# as "decayed": before the fix, servo_lag.envelope_growth() mapped every failed
# fit to -inf, which every downstream sign test then counted as stable.
# --------------------------------------------------------------------------
OK = "OK"
INDETERMINATE = "INDETERMINATE"
# Growth classes from growth_class(): only DECAYING may be counted as stable.
GROWING, DECAYING, MARGINAL = "GROWING", "DECAYING", "MARGINAL"


def _all_finite(*xs):
    return all(np.isfinite(x) for x in xs)


# ==========================================================================
# Peak extraction (shared by every measurement below)
# ==========================================================================
def _extrema_indices(y):
    """Indices of interior local extrema: where the first difference changes sign.

    Flat runs (dy == 0, possible when a ZOH holds a value) are handled by
    forward-filling the previous non-zero sign, so a plateau does not register
    as two spurious extrema.
    """
    dy = np.diff(np.asarray(y, float))
    s = np.sign(dy)
    # forward-fill zeros with the last non-zero sign
    nz = np.flatnonzero(s)
    if len(nz) == 0:
        return np.empty(0, int)
    fill = np.maximum.accumulate(np.where(s != 0, np.arange(len(s)), 0))
    fill[:nz[0]] = nz[0]
    s = s[fill]
    return np.flatnonzero(s[:-1] != s[1:]) + 1


def refined_peaks(t, y):
    """Sub-sample extrema (t_pk, y_pk) by parabolic interpolation.

    At ~100 samples/cycle a raw argmax underestimates a sinusoid peak by
    ~(w*dt)^2/8; the 3-point parabola removes that to ~1e-7. This matters for
    the amplitude sweeps in Section 4, where we are fitting an exponent to
    amplitudes that differ by only a factor of a few.
    """
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    idx = _extrema_indices(y)
    idx = idx[(idx > 0) & (idx < len(y) - 1)]
    if len(idx) == 0:
        return np.empty(0), np.empty(0)
    ym, y0, yp = y[idx - 1], y[idx], y[idx + 1]
    denom = ym - 2.0 * y0 + yp
    shift = np.where(np.abs(denom) > 0, 0.5 * (ym - yp) / np.where(denom == 0, 1.0, denom), 0.0)
    shift = np.clip(shift, -0.5, 0.5)
    dt = t[1] - t[0]
    return t[idx] + shift * dt, y0 - 0.25 * (ym - yp) * shift


def dc_offset(t, y):
    """Robust DC level of an oscillation: median of consecutive-extrema midpoints.

    Works for growing, decaying and steady envelopes alike (the mean does not:
    a truncated non-integer number of cycles biases it). Returns 0.0 if there
    are not enough extrema to form a midpoint.
    """
    _, yp = refined_peaks(t, y)
    if len(yp) < 2:
        return 0.0
    return float(np.median(0.5 * (yp[:-1] + yp[1:])))


# ==========================================================================
# Section 1a -- exponential envelope fit
# ==========================================================================
@dataclass
class EnvelopeFit:
    sigma: float = np.nan        # growth rate, 1/s  (>0 grows, <0 decays)
    sigma_se: float = np.nan     # standard error of sigma from the ln-fit
    r2: float = np.nan           # R^2 of ln|peak| vs t
    resid_rms: float = np.nan    # residual RMS in ln units (dimensionless)
    n_peaks: int = 0             # peaks actually used
    sigma_pos: float = np.nan    # fit over positive peaks only
    sigma_neg: float = np.nan    # fit over negative peaks only
    A0: float = np.nan           # fitted envelope amplitude at t_lo
    t_lo: float = np.nan
    t_hi: float = np.nan
    dc: float = 0.0
    reason: str = ""             # non-empty => sigma is NaN and why

    @property
    def ok(self):
        return self.reason == ""

    @property
    def status(self):
        """OK only if the fit ran AND sigma, its standard error are finite."""
        return OK if (self.ok and _all_finite(self.sigma, self.sigma_se)) else INDETERMINATE


def growth_class(fit, nsig=3.0):
    """Stability verdict from an EnvelopeFit, refusing to guess.

    GROWING   -- status OK and sigma - nsig*se > 0
    DECAYING  -- status OK and sigma + nsig*se < 0   (the ONLY 'stable' verdict)
    MARGINAL  -- status OK but the sign of sigma is not resolved at nsig*se
                 (a sustained oscillation lands here; it is not 'stable')
    INDETERMINATE -- the fit failed / is non-finite. Never counted as stable.
    """
    if fit.status != OK:
        return INDETERMINATE
    if fit.sigma - nsig * fit.sigma_se > 0:
        return GROWING
    if fit.sigma + nsig * fit.sigma_se < 0:
        return DECAYING
    return MARGINAL


def _lnfit(tp, ap):
    """Least-squares ln(a) = ln(A0) + sigma*t. Returns (sigma, sigma_se, r2, rms, intercept)."""
    if len(tp) < 3:
        return np.nan, np.nan, np.nan, np.nan, np.nan
    la = np.log(ap)
    coef, cov = np.polyfit(tp, la, 1, cov=True)
    sigma, inter = coef
    pred = np.polyval(coef, tp)
    resid = la - pred
    ss_res = float(resid @ resid)
    ss_tot = float(((la - la.mean()) ** 2).sum())
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else np.nan
    return (float(sigma), float(np.sqrt(cov[0, 0])), r2,
            float(np.sqrt(ss_res / len(la))), float(inter))


def envelope_fit(t, y, t_lo=0.0, t_hi=None, min_peaks=4, floor_rel=1e-13):
    """Exponential growth/decay rate of the oscillation envelope of y over
    t in [t_lo, t_hi].

    Method
    ------
    1. Window the signal.
    2. Subtract the DC level (see dc_offset) -- a steady-state offset would
       otherwise flatten the log-envelope and bias sigma toward 0.
    3. Extract sub-sample extrema, drop any whose magnitude has fallen into
       float round-off (|a| < floor_rel * max|a|), and fit ln|a| = ln A0 + sigma*t.
    4. Fit positive and negative peaks separately as a consistency check --
       a large pos/neg disagreement means the waveform is asymmetric and the
       single sigma should not be trusted.

    Returns an EnvelopeFit; on failure sigma is NaN and `reason` says why.
    Never returns a fabricated number.
    """
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    t_hi = float(t[-1]) if t_hi is None else float(t_hi)
    m = (t >= t_lo) & (t <= t_hi)
    if m.sum() < 8:
        return EnvelopeFit(t_lo=t_lo, t_hi=t_hi, reason="window too short")
    tw, yw = t[m], y[m]

    dc = dc_offset(tw, yw)
    tp, yp = refined_peaks(tw, yw - dc)
    if len(yp) == 0:
        return EnvelopeFit(t_lo=t_lo, t_hi=t_hi, dc=dc, reason="no extrema in window")

    a = np.abs(yp)
    amax = a.max()
    if amax <= 0:
        return EnvelopeFit(t_lo=t_lo, t_hi=t_hi, dc=dc, reason="signal identically at DC")
    keep = a > floor_rel * amax
    tp, yp, a = tp[keep], yp[keep], a[keep]
    if len(a) < min_peaks:
        return EnvelopeFit(t_lo=t_lo, t_hi=t_hi, dc=dc, n_peaks=int(len(a)),
                           reason=f"only {len(a)} usable peaks (< {min_peaks})")

    sigma, se, r2, rms, inter = _lnfit(tp, a)
    pos, neg = yp > 0, yp < 0
    s_pos = _lnfit(tp[pos], a[pos])[0] if pos.sum() >= 3 else np.nan
    s_neg = _lnfit(tp[neg], a[neg])[0] if neg.sum() >= 3 else np.nan
    return EnvelopeFit(sigma=sigma, sigma_se=se, r2=r2, resid_rms=rms,
                       n_peaks=int(len(a)), sigma_pos=s_pos, sigma_neg=s_neg,
                       A0=float(np.exp(inter + sigma * t_lo)),
                       t_lo=float(t_lo), t_hi=t_hi, dc=dc)


# ==========================================================================
# Section 1b -- log-decrement damping ratio
# ==========================================================================
@dataclass
class LogDec:
    zeta: float = np.nan       # from the widest span available
    delta: float = np.nan      # logarithmic decrement over n cycles
    n_cycles: int = 0          # n actually used (widest span)
    zeta_cycle_mean: float = np.nan   # mean of the per-cycle (n=1) estimates
    zeta_cycle_std: float = np.nan    # spread => trustworthiness
    zeta_cycle_min: float = np.nan
    zeta_cycle_max: float = np.nan
    n_peaks: int = 0
    reason: str = ""

    @property
    def ok(self):
        return self.reason == ""

    @property
    def status(self):
        return OK if (self.ok and _all_finite(self.zeta, self.delta)) else INDETERMINATE


def log_decrement(t, y, t_lo=0.0, t_hi=None, sign=+1):
    """Damping ratio by log decrement over same-sign peaks.

        delta = (1/n) * ln( x_i / x_{i+n} )        (n cycles apart)
        zeta  = delta / sqrt(4*pi^2 + delta^2)

    `sign` selects peaks (+1) or troughs (-1). Uses the widest span available
    for the headline number (largest n => smallest sensitivity to peak noise)
    and ALSO reports the per-cycle (n=1) spread, so a drifting or non-
    exponential envelope is visible rather than averaged away.

    Only meaningful for a DECAYING oscillation: for a growing one delta < 0 and
    zeta comes out negative, which is reported honestly rather than clipped.
    """
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    t_hi = float(t[-1]) if t_hi is None else float(t_hi)
    m = (t >= t_lo) & (t <= t_hi)
    tw, yw = t[m], y[m]
    if len(tw) < 8:
        return LogDec(reason="window too short")
    dc = dc_offset(tw, yw)
    tp, yp = refined_peaks(tw, yw - dc)
    sel = (yp > 0) if sign > 0 else (yp < 0)
    x = np.abs(yp[sel])
    if len(x) < 2:
        return LogDec(n_peaks=int(len(x)), reason=f"only {len(x)} same-sign peaks (< 2)")
    keep = x > 1e-13 * x.max()
    x = x[keep]
    if len(x) < 2:
        return LogDec(n_peaks=int(len(x)), reason="peaks fell into round-off")

    def z_of(d):
        return d / np.sqrt(4.0 * np.pi ** 2 + d ** 2)

    n = len(x) - 1
    delta = float(np.log(x[0] / x[-1]) / n)
    per = np.log(x[:-1] / x[1:])              # per-cycle decrements
    zc = z_of(per)
    return LogDec(zeta=float(z_of(delta)), delta=delta, n_cycles=n,
                  zeta_cycle_mean=float(zc.mean()), zeta_cycle_std=float(zc.std(ddof=1)) if len(zc) > 1 else 0.0,
                  zeta_cycle_min=float(zc.min()), zeta_cycle_max=float(zc.max()),
                  n_peaks=int(len(x)))


# ==========================================================================
# Section 1c -- measured oscillation frequency
# ==========================================================================
@dataclass
class Freq:
    w_peak: float = np.nan      # rad/s, from same-sign peak spacing
    w_peak_std: float = np.nan  # spread of the per-period estimates
    n_periods: int = 0
    w_fft: float = np.nan       # rad/s, from the interpolated FFT peak
    reason: str = ""

    @property
    def ok(self):
        return self.reason == ""

    @property
    def status(self):
        """OK only if the PEAK-SPACING period is finite (w_peak is the number
        every caller reports). An FFT-only result is INDETERMINATE."""
        return OK if (self.ok and np.isfinite(self.w_peak)) else INDETERMINATE


def osc_frequency(t, y, t_lo=0.0, t_hi=None):
    """Oscillation frequency, two independent ways.

    w_peak: spacing between consecutive SAME-SIGN peaks. This is a full period
        and needs no half-wave-symmetry assumption (a clipped waveform is
        symmetric here, but we do not want to depend on that).
    w_fft : peak of the Hann-windowed rFFT, refined by a 3-point parabola in
        log-magnitude. Independent of peak detection entirely.

    Reported together on purpose: if they disagree the waveform is not a single
    dominant oscillation and any single "the frequency" is meaningless.
    """
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    t_hi = float(t[-1]) if t_hi is None else float(t_hi)
    m = (t >= t_lo) & (t <= t_hi)
    tw, yw = t[m], y[m]
    if len(tw) < 16:
        return Freq(reason="window too short")
    dc = dc_offset(tw, yw)
    yw = yw - dc

    tp, yp = refined_peaks(tw, yw)
    w_pk, w_sd, npd = np.nan, np.nan, 0
    pos = tp[yp > 0]
    if len(pos) >= 2:
        per = np.diff(pos)
        npd = len(per)
        w_pk = float(2 * np.pi / per.mean())
        w_sd = float(2 * np.pi * per.std(ddof=1) / per.mean() ** 2) if npd > 1 else 0.0

    dt = tw[1] - tw[0]
    win = np.hanning(len(yw))
    sp = np.abs(np.fft.rfft(yw * win))
    fr = np.fft.rfftfreq(len(yw), dt)
    j = int(np.argmax(sp[1:]) + 1)
    w_fft = np.nan
    if 0 < j < len(sp) - 1 and sp[j] > 0:
        lm, l0, lp = np.log(sp[j - 1] + 1e-300), np.log(sp[j] + 1e-300), np.log(sp[j + 1] + 1e-300)
        den = lm - 2 * l0 + lp
        sh = 0.5 * (lm - lp) / den if den != 0 else 0.0
        w_fft = float(2 * np.pi * (fr[j] + np.clip(sh, -0.5, 0.5) * (fr[1] - fr[0])))
    reason = "" if (np.isfinite(w_pk) or np.isfinite(w_fft)) else "no periodicity found"
    return Freq(w_peak=w_pk, w_peak_std=w_sd, n_periods=npd, w_fft=w_fft, reason=reason)


# ==========================================================================
# Amplitude and harmonic content
# ==========================================================================
@dataclass
class AmplitudeFit:
    """Mean |refined extremum| about DC. Unpacks as (mean, std, n) so existing
    `A, sd, n = peak_amplitude(...)` call sites keep working; .status says
    whether the numbers mean anything."""
    mean: float = np.nan
    std: float = np.nan
    n: int = 0
    reason: str = ""

    def __iter__(self):
        return iter((self.mean, self.std, self.n))

    @property
    def status(self):
        return OK if (self.reason == "" and self.n >= 2 and np.isfinite(self.mean)) \
            else INDETERMINATE


def peak_amplitude(t, y, t_lo=0.0, t_hi=None):
    """AmplitudeFit (mean, std, n) of |refined extrema| about DC in the window.

    Mean of |extrema| -- not max|y| -- so a single outlier cannot set the
    amplitude, and so a still-growing envelope shows up as a large std.
    Fewer than 2 extrema => INDETERMINATE with NaN mean.
    """
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    t_hi = float(t[-1]) if t_hi is None else float(t_hi)
    m = (t >= t_lo) & (t <= t_hi)
    if m.sum() < 8:
        return AmplitudeFit(reason="window too short")
    dc = dc_offset(t[m], y[m])
    _, yp = refined_peaks(t[m], y[m] - dc)
    if len(yp) < 2:
        return AmplitudeFit(n=int(len(yp)), reason=f"only {len(yp)} extrema (< 2)")
    a = np.abs(yp)
    return AmplitudeFit(mean=float(a.mean()), std=float(a.std(ddof=1)), n=int(len(a)))


def thd(t, y, w0, t_lo=0.0, t_hi=None, n_harm=9):
    """Total harmonic distortion of y at fundamental w0, by least-squares fit.

    Fits  y ~ c + sum_{h=1..H} [a_h cos(h w0 t) + b_h sin(h w0 t)]  and returns
    sqrt(sum_{h>=2} A_h^2) / A_1.  A least-squares harmonic fit is used rather
    than an FFT bin ratio because the window contains a non-integer number of
    periods, and the resulting spectral leakage would masquerade as distortion.
    """
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    t_hi = float(t[-1]) if t_hi is None else float(t_hi)
    m = (t >= t_lo) & (t <= t_hi)
    tw, yw = t[m], y[m]
    if len(tw) < 32 or not np.isfinite(w0) or w0 <= 0:
        return np.nan
    cols = [np.ones_like(tw)]
    for h in range(1, n_harm + 1):
        cols += [np.cos(h * w0 * tw), np.sin(h * w0 * tw)]
    A = np.column_stack(cols)
    c, *_ = np.linalg.lstsq(A, yw, rcond=None)
    amp = np.hypot(c[1::2], c[2::2])          # A_h for h = 1..H
    if amp[0] <= 0:
        return np.nan
    return float(np.sqrt((amp[1:] ** 2).sum()) / amp[0])


# ==========================================================================
# Onset bisection on sigma
# ==========================================================================
def bisect_onset(sigma_of, lo, hi, tol=0.02, max_iter=60):
    """wn where sigma(wn) crosses zero, by bisection. Requires a sign change.

    `sigma_of(wn) -> float` must return the envelope growth rate. Returns
    (wn_onset, n_evals) or (nan, n_evals) if the bracket does not straddle zero
    (reported, never silently extrapolated).
    """
    n = 0
    s_lo, s_hi = sigma_of(lo), sigma_of(hi)
    n += 2
    if not (np.isfinite(s_lo) and np.isfinite(s_hi)) or s_lo > 0 or s_hi < 0:
        return np.nan, n
    while hi - lo > tol and n < max_iter:
        mid = 0.5 * (lo + hi)
        s = sigma_of(mid)
        n += 1
        if not np.isfinite(s):
            return np.nan, n
        if s < 0:
            lo, s_lo = mid, s
        else:
            hi, s_hi = mid, s
    return 0.5 * (lo + hi), n


def bisect_predicate(is_unstable, lo, hi, tol=0.02, max_iter=80):
    """Boundary where a boolean stability predicate flips, by bisection.

    Used instead of bisect_onset when the far end of the bracket diverges so
    violently that the signal reaches the actuator clamp before enough peaks
    exist to fit sigma. Rather than fabricate a sigma for those runs, the caller
    classifies them: a run started at 1e-5 deg that reaches a 5 deg clamp has
    grown by ~3800x and is unstable by any definition.

    Near the boundary no saturation occurs, so the flip point IS the sigma sign
    change -- the predicate only differs from sign(sigma) far from the root,
    where it does not affect the answer.

    Returns (boundary, n_evals) or (nan, n_evals) if the bracket does not
    straddle the flip.
    """
    n = 0
    a, b = is_unstable(lo), is_unstable(hi)
    n += 2
    if a is None or b is None or a or not b:
        return np.nan, n
    while hi - lo > tol and n < max_iter:
        mid = 0.5 * (lo + hi)
        u = is_unstable(mid)
        n += 1
        if u is None:
            return np.nan, n
        if u:
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi), n


def fit_through_origin(x, y):
    """Least-squares slope of y = m*x (no intercept), with standard error.

    Used for the Section-2 prediction "onset wn vs 1/tau_eff is a line through
    the origin of slope 2*zeta". Returns (slope, slope_se, r2).
    """
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    m = float((x @ y) / (x @ x))
    resid = y - m * x
    dof = max(len(x) - 1, 1)
    s2 = float(resid @ resid) / dof
    se = float(np.sqrt(s2 / (x @ x)))
    ss_tot = float(((y - y.mean()) ** 2).sum())
    r2 = 1.0 - float(resid @ resid) / ss_tot if ss_tot > 0 else np.nan
    return m, se, r2


# ==========================================================================
# Exact sampled-data stability boundary (ground truth for the onset sweeps)
# ==========================================================================
def expm_taylor(M, terms=24):
    """Matrix exponential by scaling-and-squaring Taylor series (numpy only).

    The project is numpy + matplotlib, so no scipy.linalg.expm. Verified against
    RK4 integration of Xdot = A X to 8e-15 on the matrices used here.
    """
    M = np.asarray(M, float)
    nrm = np.abs(M).sum(axis=1).max()
    s = max(0, int(np.ceil(np.log2(nrm))) + 4) if nrm > 0 else 0
    A = M / (2.0 ** s)
    E = np.eye(A.shape[0])
    T = np.eye(A.shape[0])
    for j in range(1, terms + 1):
        T = T @ A / j
        E = E + T
    for _ in range(s):
        E = E @ E
    return E


def zoh_discretize(A, B, dt):
    """Exact zero-order-hold discretization: x[i+1] = Ad x[i] + Bd u[i].

    Uses the standard block trick expm([[A, B], [0, 0]] * dt), whose top-left
    block is Ad = e^{A dt} and top-right is Bd = int_0^dt e^{As} ds B.
    """
    A = np.asarray(A, float)
    B = np.asarray(B, float).reshape(A.shape[0], -1)
    n = A.shape[0]
    M = np.zeros((n + B.shape[1], n + B.shape[1]))
    M[:n, :n] = A
    M[:n, n:] = B
    E = expm_taylor(M * dt)
    return E[:n, :n], E[:n, n:]


def sampled_closed_loop(wn, zeta, dt_ctrl, tau, k):
    """Closed-loop state-transition matrix of the EXACT sampled-data system.

    Continuous plant + servo, states x = [theta, omega, delta_servo]:
        theta_dot = omega
        omega_dot = k * delta_servo
        delta_servo_dot = (u - delta_servo)/tau
    with u held over each control period and computed from the sampled state,
        u[i] = -Kp theta[i] - Kd omega[i],   Kp = wn^2/k, Kd = 2 zeta wn/k.
    tau = 0 drops the servo state (u feeds the plant directly).

    This is the small-signal truth for the sim: no clamp, no integrator error,
    the sample-and-hold represented exactly rather than by any tau_eff fudge.
    """
    Kp, Kd = wn ** 2 / k, 2 * zeta * wn / k
    if tau > 0:
        A = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, k], [0.0, 0.0, -1.0 / tau]])
        B = np.array([[0.0], [0.0], [1.0 / tau]])
        K = np.array([[Kp, Kd, 0.0]])
    else:
        A = np.array([[0.0, 1.0], [0.0, 0.0]])
        B = np.array([[0.0], [k]])
        K = np.array([[Kp, Kd]])
    Ad, Bd = zoh_discretize(A, B, dt_ctrl)
    return Ad - Bd @ K


def sampled_boundary(zeta, dt_ctrl, tau, k, lo=1.0, hi=1e5, iters=200):
    """(wn_crit, w_osc) where the sampled closed loop's spectral radius hits 1.

    w_osc is the oscillation frequency implied by the critical eigenvalue,
    arg(z)/dt_ctrl -- the frequency the marginal mode actually rings at, which
    is what Section 1c's measured frequency should be compared against.
    """
    def rho(wn):
        return max(abs(np.linalg.eigvals(sampled_closed_loop(wn, zeta, dt_ctrl, tau, k))))
    if rho(lo) >= 1.0:
        return np.nan, np.nan
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        if rho(mid) < 1.0:
            lo = mid
        else:
            hi = mid
    wn = 0.5 * (lo + hi)
    ev = np.linalg.eigvals(sampled_closed_loop(wn, zeta, dt_ctrl, tau, k))
    z = ev[np.argmax(np.abs(ev))]
    return wn, float(abs(np.angle(z)) / dt_ctrl)


def fit_loglog(x, y):
    """Power-law exponent: fit ln y = p*ln x + c. Returns (p, p_se, prefactor, r2)."""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    good = (x > 0) & (y > 0) & np.isfinite(x) & np.isfinite(y)
    x, y = x[good], y[good]
    if len(x) < 3:
        return np.nan, np.nan, np.nan, np.nan
    coef, cov = np.polyfit(np.log(x), np.log(y), 1, cov=True)
    pred = np.polyval(coef, np.log(x))
    resid = np.log(y) - pred
    ss_tot = float(((np.log(y) - np.log(y).mean()) ** 2).sum())
    r2 = 1.0 - float(resid @ resid) / ss_tot if ss_tot > 0 else np.nan
    return float(coef[0]), float(np.sqrt(cov[0, 0])), float(np.exp(coef[1])), r2
