Routh Hurtwiz is a way to determine whether any poles are unstable without explicitly solving for every pole.

Our closed loop characteristic equation is 
τs^3 + s^2 + kKds + kKp  = 0

For stability, every pole must have a negative real part. 
Real(s) < 0 means the system is stable, its response will decay over time, and the pole sits in the left half of the complex plane
Re(s) = 0 means it is marginally stable, will not return to zero or blow up (constant), sustained oscillation
Re(s) > 0 means the system is unstable, grows

Normally, you could solve the cubic and inspect each root, but using Routh Hurtwitz we can tell how many poles are in the right half plane using only the polynomial's coefficients

The rule for a cubic a_3s^3+a_2s^2+a_1s+a_0=0:
- All coefficients have to be the same sign
- a_2 * a_1 > a_3 * a_0 

The second rule is only required when it is a cubic, which is why we have to now consider it in phase 0.3 due to the third pole [Phase 0.3 No. 4 Introduction of Third Pole 7.24.26](Phase%200.3%20No.%204%20Introduction%20of%20Third%20Pole%207.24.26.md)

Now we apply it to our equation τs^3 + s^2 + kKds + kKp  = 0:

a_3 = τ
a_2 = 1
a_1 = kKd
a_0 = kKp

assume all coefficients are positive.
 a_2 * a_1 > a_3 * a_0:
 1 * (kKd) > τ *  (kKp)
 Kd > τ * Kp

What this means is that commanded damping (Kd) has to be greater than negative damping caused by servo lag (τ * Kp)

This helps us balance what Kp, Kd, and servo speed should be

We can also convert it into a bandwidth limit
Kp = ωₙ²/k
Kd = 2ζωₙ/k
substitute into  Kd > τ * kKp
2ζωₙ/k > τ * ωₙ²/k
2ζ > τ * ωₙ
ωₙ < 2ζ /τ 

This rule says that the desired damping ratio cannot be made arbitrarily fast relative to the servo. Correction speed has to be less than twice the damping ratio divided by servo lag amount

Verified symbolically in Mathematica: [Phase 0.3 No. 28 Mathematica Verification 11.29.26](Phase%200.3%20No.%2028%20Mathematica%20Verification%2011.29.26.md)
