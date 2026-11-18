> [!important] Review correction — 2026-11-17
> The final claim that no Phase 0.6 controller can change this bound is withdrawn. The pole-sum argument applies to this continuous PD structure; servo-state feedback changes that polynomial. Repeated poles also affect finite-time settling. The scope paragraph is the applicable restriction. See [phase-0.3-index](../phase-0.3-index.md) for the connected current drafts. Original text is retained below as learning history.

(AI written, claude opus 5 + sol 5.6)
## The bound

Characteristic equation: `τs³ + s² + kK_d·s + kK_p = 0`

PD gains touch only the s¹ and s⁰ coefficients. They cannot change the s²
coefficient, so by Vieta the pole sum is fixed no matter how you tune:

$$s_1+s_2+s_3=-\frac{1}{\tau}$$

Pushing some poles left **forces** another right. It is a fixed budget being
redistributed, not decay being created. Best possible sharing is equal thirds:

$$\boxed{\alpha_{\max}=\frac{1}{3\tau}}$$

τ = 10.6 ms → α_max ≈ 31.4 s⁻¹.

## The equal-real-part family

The bound constrains **real parts**, not pole locations. Any placement with all
three real parts at −1/(3τ) achieves it:

$$s_1=-\tfrac{1}{3\tau},\qquad s_{2,3}=-\tfrac{1}{3\tau}\pm jb$$

All share the envelope e^(−t/3τ). The triple root (b = 0) is the non-ringing
member — **not** the fastest.

| τ = 10.6 ms | b = 0 | b = 31.4 |
|---|---:|---:|
| asymptotic decay | 31.4 | 31.4 |
| design ωₙ | 18.1 | 25.6 |
| design ζ | 0.866 | 0.817 |
| **actual pair ζ** | — | **0.707** |
| 10–90% rise | 134 ms | **80 ms** |
| **2% settling** | **239 ms** | **137 ms** |
| overshoot | none | none |

Both K_p and K_d stay positive across the family, so every member is reachable
with ordinary PD.

**Why b = 0 loses despite sharing the bound:** repeated poles generate t and t²
prefactors. Error is e^(−pt)(1 + pt + (pt)²/2); the bracket climbs to ~36 before
the exponential wins, delaying the 2% crossing to pt ≈ 7.5 vs pt ≈ 4.3 for
b = p. Equal asymptotic decay ≠ equal settling time.

**No overshoot at b = p** because the error e^(−pt)(2 − cos pt + sin pt) has
minimum 2 − √2 > 0 — it never changes sign. The pair rings inside the response
without the output crossing setpoint.

> ⚠️ Assumes **derivative on measurement only**: δ_cmd = −K_p(θ − θ_ref) − K_d·θ̇.
> If the D term also sees the reference, the loop gains a zero at −p/2 (well
> right of every pole) → real overshoot plus derivative kick on step commands.

## Design ζ vs actual pair ζ

`K_p = ωₙ²/k`, `K_d = 2ζωₙ/k` define the *gains*. Once servo dynamics are in the
loop these labels stop matching the modes: at b = 31.4, design ζ = 0.817 but the
pair's true ζ = −a/√(a²+b²) = 0.707. Report actual poles, decay rate, and ringing
frequency — not the ζ used to compute gains. (See No. 7.)

## Scope

Holds only for: rigid-body plant, first-order servo, continuous-time PD, no
saturation / rate limits / filters / flex modes. **Adding dynamic states — an
integrator, observer, or lead filter — changes the polynomial and this specific
three-pole bound no longer applies unchanged.**

**Sampling / ZOH.** `τ_eff ≈ τ + Δt_ctrl/2` is a valid *phase* approximation, but
extending the bound to 1/(3τ_eff) is a **heuristic, not a theorem** — 1/(3τ)
rests on a third-order pole sum, and a transport delay e^(−sΔt) has no finite
poles for Vieta to constrain. Delay also introduces **non-minimum-phase behavior**
(RHP zero at +2/Δt under first-order Padé) that no choice of τ_eff captures.

> [!summary]
> Pole real parts must sum to −1/τ, so the best equal sharing gives
> α_max = 1/(3τ). Every equal-real-part placement hits it; the triple root is the
> non-ringing member but settles *slower* (239 ms vs 137 ms) because of t, t²
> prefactors. The bound is asymptotic decay only — not rise or settling time.
> **Only a faster servo raises it.** No controller in Phase 0.6 can.
