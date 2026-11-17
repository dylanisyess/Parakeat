> [!important] Review correction — 2026-11-17
> “No hidden state” means no over-rail state in the bounded-input first-order model, assuming an initially in-range servo. The servo remains a state. Lag-then-clamp has an internal over-rail state with windup-like recovery, but the first-order lag is not literally a second pure integrator or a validated mechanical-stop model. See [phase-0.3-index](../phase-0.3-index.md) for the connected current drafts. Original text is retained below as learning history.


Two ways to compose the clamp and the servo, modelling different physical things:

**clamp → lag** (recommended default): δ_raw → clamp to ±5° → servo. The servo chases a value it can always reach. A first-order lag driven by a bounded input stays bounded, so δ_act never exceeds the stop and there is no hidden state.

**lag → clamp**: the servo's internal state integrates toward the unclamped command (ex: 20 degrees) while the output sits at 5°. When δ_cmd returns inside range, the state must decay from 20° back below 5° before the output moves at all. That's several τ of dead time. This is a second windup integrator, hidden inside your servo model, and it would contaminate the 0.2 anti-windup results with an effect that has nothing to do with the controller's integrator. The servo state would also have integral windup.

Ways to clamp include firmware (servo never receives an out of range command) and mechanical (in the servo itself)
