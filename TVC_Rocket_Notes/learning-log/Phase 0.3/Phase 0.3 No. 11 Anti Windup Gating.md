
We want to keep anti windup as it was in phase 0.2. Anti windups should only be on during saturation. We used it because δ_cmd does not equal δ_act during saturation, and that discrepancy causes integrator windup. However, because δ_cmd will never be equal to δ_act due to lag, back-calculation fed (δ_act − δ_raw) would bleed the integrator continuously with nothing saturated, destroying the steady-state error rejection the integrator exists to provide.

Anti windup is a treatment for nonlinearity. Lag is a pole. It is already accounted for in the linear model and design.

