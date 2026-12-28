# PPO navigation efficiency

This paused investigation concerns Move/Wait v2, separate from the current
[Round 7 doorway-obstacle comparison](PLAN.md).

**Analysis complete. Stop for review.** The [efficiency review](DEBUG.md#navigation-efficiency-review)
identifies sustained recovery after blockage as the priority. Successful
blocked flights at 400,030 steps traveled a median 1.71 times the estimated
route and took 2.17 times the estimated travel time. Open flights remained
efficient overall, with occasional excessive rotation after Stage 2 training.

The [frozen local-goal trial](DEBUG.md#frozen-ppo-with-local-goals) found
no net arrival gain on six selected trips. Keep local goals experimental.
Use the 1 m handoff as a comparison point and check whether PPO follows
the next leg after clearing a corner.

## Paused recovery direction

Keep PPO horizontal. A dedicated selector knows the destination and gives
PPO one directly visible target with a clear loaded sweep. Start with
free cells 1.5–4 m away and a 1 m intermediate handoff. Preserve the final
arrival tolerance. Score progress, clearance, exploration, revisits and
steering. In recovery, favor unexplored alternatives and allow detours.

Keep the target stable through safe waits. Reconsider it on handoff, lost
reachability, persistent blockage, failed progress or a clear final approach.
Signal target changes to PPO, reset goal progress and retain motion history.
Keep the shared speed default until learned speed selection is evaluated.

Compare against direct-goal recovery with matched parent, budget and starts.
Measure the opt-in critic correction separately.

## Proposed evaluation for the next training design

- Compare paired mirrored detours by opening side and speed. Check time to
  clear, continued route progress, revisits and arrival after release.
- Keep safety and arrival gates. Reduce median and p90 path and time ratios
  on common blocked arrivals. Report rescues, regressions and timeouts separately.
- Keep open-flight p90 time ratio ≤1.10 and inspect every full turn.
- Ultimately verify safe, efficient loaded flights around static and moving
  obstacles in Unity’s `TwoWarehouseDelivery` with ROS connected. Other
  warehouses remain optional.

Preserve Round 7, existing runs and sealed holdouts. No training or deployment.

## Recovery review before Stage 3

Stages 3–6 remain paused. The current curriculum requires ≥98/100 open
and ≥95/100 static arrivals per seed, zero contacts and no unresolved
persistent failures. Flag timeouts with ≥2 net turns and <0.5 m best route
improvement in the final 100 s, or ≥100 s of continuous denial or Wait.

## Isolated experiments

### Recovery control entry points

The critic fix remains a separate hypothesis. If later authorized, use
[control.py](../Training/ppo_avoidance/diagnostics/control.py) with
`prepare --treatment critic_old_value_key` in fresh output. Check the
24-hour budget, match the 200,019-step parent, seeds 21/22 and rewards,
and compare paired results on 101/102.

## Frozen v2 reference

Keep the [observation contract](ARCHITECTURE.md#data-flow-and-essential-contracts).
Inputs 28–31 use [Unity](../Unity/Assets/PPO/Scripts/RecoveryMemory.cs) and
[ROS](../ROS1/package/python/drone_sorting/mapping/ppo_recovery.py) history.

| Index | Calculation |
| --- | --- |
| 28 | Seconds since best goal distance improved by ≥0.5 m, divided by 30. |
| 29 | Returns within 0.2 m after leaving beyond 0.4 m over 30 s, divided by 3. |
| 30 | Net clockwise turn over 10 s divided by 720°. |
| 31 | Displacement divided by path length over 10 s, zero below 0.05 m travel. |

Clamp signed turning to [−1, 1] and the other three inputs to [0, 1].
