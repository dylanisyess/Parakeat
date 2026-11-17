System poles refer to mathematical values that describe a system's natural behavior, especially its stability and oscillations.

For a linear system with transfer function
H(s) = N(s)/D(s)
the poles are values of s that make the denominator zero:
D(s) = 0

Ex:
H(s) = 1/(s^2 + 2s +5)
s^2 + 2s +5 = 0
s = -1 +- 2i

each pole corresponds to a natural response like 
e^st = e^σt * e^iωt
where s = σ + iω
σ < 0 -> response decays, system stable
σ > 0 -> response grows, system is unstable
σ = 0 -> oscillation persists without decay
ω determines the oscillation frequency

More about poles in [Phase 0.3 No. 4 Introduction of Third Pole 7.24.26](Phase%200.3%20No.%204%20Introduction%20of%20Third%20Pole%207.24.26.md) and mainly [Phase 0.3 No. 5 Routh Hurwitz on a Cubic 7.25.26](Phase%200.3%20No.%205%20Routh%20Hurwitz%20on%20a%20Cubic%207.25.26.md)
