Similar to the first failure in [Phase 0.2 No. 3 failures accounted for 2026.7.12](../Phase%200.2/Phase%200.2%20No.%203%20failures%20accounted%20for%202026.7.12.md), where δ_cmd does not equal δ_act. However, because we now account for servo lag, it always does not equal each other.


|                            | 0.2 clamp                            | 0.3 lag                                  |
| -------------------------- | ------------------------------------ | ---------------------------------------- |
| When Violated              | episodic (only when saturated)       | Permanent                                |
| Nature                     | nonlinear                            | linear                                   |
| does linear model survive? | no, voided for the duration          | yes, enlarged                            |
| the fix                    | budget at design so peaks fit inside | absorb into the model (3rd order design) |
| runtime mitigation         | anti windup                          | none needed                              |

Permanent violation is actually the easier problem because it break it linearly. The new framework using the third pole and redesign against the cubic solves the issue.
