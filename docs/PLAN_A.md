# PPO warehouse navigation on exp/PPO

**Next decision** — Can a frozen policy handle the warehouse approaches
safely and efficiently, or does the evidence justify a new training run?
Start with offline diagnosis. Keep the deployed model and milestone3 intact.

## 1. Establish a reproducible baseline

Follow [the laptop handoff](HANDOFF.md#next-action). Record the code revision,
Unity scene and traffic configuration, model hashes, runtime versions, seeds,
start poses and speed profiles with each run. Use fresh output directories.

Compare [PR #24](https://github.com/Dzzz83/DroneSortingProject/pull/24)
against milestone3 to isolate the PPO changes. Review its training arenas,
rewards, map export, traffic timing, occlusion and offline evaluator before
using them. Check whether its December 27 layout matches the tracked scene.
Inventory Round 9 and 10 weights and training checkpoints separately.
Report any missing artifacts and which comparisons they prevent.

Keep two policy families separate under the [observation contract](ARCHITECTURE.md#data-flow-and-essential-contracts).

- Round 7 uses 61 inputs and steering only. Verify candidate compatibility
  with ROS `ppo_traffic.py` and Unity `TrafficSensing.cs` before replay.
- Move/Wait v2 uses a grid, 32 vector inputs and explicit Wait. Its recovery
  metrics and training gates apply only to that curriculum.

## 2. Reproduce the failures

- **Entrance.** Use the [original approach evidence](https://github.com/Dzzz83/DroneSortingProject/blob/bf207798f3975ed7d649bdbb2d2d898a7d7c067b/docs/DEBUG.md#ppo-entrance-miss)
  from milestone3. Six flights took an extra 163–243 m before entry.
  Compare incoming heading, goal bearing, observed and predicted travel,
  traffic and chosen turns before the first divergence. Measure actual
  doorway crossing and distance to entry. A perimeter threshold alone
  misclassified successful approaches on the revised layout. Report each
  layout separately. A replayed steering change cannot prove a safe route.
- **Second truck.** Compare Round 7 and available candidates on identical
  starts at 1.2, 1.4 and 2.0 m/s and with dynamic speed. Verify that the
  encounter occurs. Record minimum loaded clearance for both moving and
  parked trucks, contacts, stops and successful resumption. Treat Round 10's
  reported offline gains as a hypothesis for live testing.
- **Recovery.** For Move/Wait, pair left and right detours with open controls.
  Inspect sustained progress after release, full turns, revisits, time
  waiting and time denied by the controller. Separate safe waits from stalls.

Deliver a paired results table, representative traces and a recommendation.
If an existing candidate passes offline checks, prioritize coupled validation.
If evidence is incomplete, identify the smallest missing replay or fixture.

## 3. Test one change at a time

Choose the first intervention from the observed failure. Check observation
parity before changing rewards. For repeated loops, test progress and revisit
signals. For corner recovery, compare direct goals with a visible local
target reachable by the loaded drone. The [frozen trial](DEBUG.md#frozen-ppo-with-local-goals)
showed no net arrival gain. Start with a 1 m intermediate handoff, preserve
the final tolerance and verify progress on the next leg.

Keep the controller responsible for clearance, STOP acknowledgement, restart
and the 2 m/s ceiling. Preserve intentional Wait. Test changed observations
in ROS and Unity together. From the repository root in sourced Noetic run
affected tests with `/usr/bin/python3 -m unittest -b` and
`bash ROS1/scripts/run_typecheck.sh` after Python changes. Compile C# changes
in the configured Unity Editor and inspect compiler logs.

## 4. Train only if justified and authorized

Specify the parent checkpoint, treatment, matched seeds, compute budget,
stop criteria and output directory before launch. Compare with an unchanged
control. Progress from open and static routes to blocked paths, entrances,
moving traffic and full missions. Keep Move/Wait stages 3–6 paused pending
review. Preserve sealed holdouts and all baseline models.

### Recovery review before Stage 3

Require ≥98/100 open and ≥95/100 static arrivals per seed, zero contacts
and no unresolved persistent failures. Flag timeouts with ≥2 net turns and
<0.5 m best route improvement in the final 100 s, or ≥100 s of continuous
denial or Wait. Target open-flight p90 time ratio ≤1.10.

### Isolated experiments

Keep the critic correction separate from navigation changes. If selected,
use the [control runner](../Training/ppo_avoidance/diagnostics/control.py)
with matched parent, rewards, seeds and budget.

## 5. Verify the candidate in ROS and Unity

Use one connected TwoWarehouseDelivery session. Match course, traffic,
starts and speed profiles across the candidate, Round 7 and reference
planners. Report arrivals, regressions, rescues, contacts, clearance and
timeouts across all trials. Compare median and p90 path and time ratios
on common arrivals. Require improved blocked-route efficiency without
lost arrivals or safety regressions. Inspect close passes individually.

Verify continuous attachment, obstacle clearance and stopped arrival with
an empty queue. Require physical pickup and placement evidence for any
end-to-end delivery claim.
Record inconclusive trials separately. Keep deployment a separate decision.

## Frozen v2 reference

Check [Unity](../Unity/Assets/PPO/Scripts/RecoveryMemory.cs) against
[ROS](../ROS1/package/python/drone_sorting/mapping/ppo_recovery.py).
Clamp signed turning to [−1, 1] and the other inputs below to [0, 1].

| Index | Calculation |
| --- | --- |
| 28 | Seconds since best goal distance improved by ≥0.5 m, divided by 30. |
| 29 | Returns within 0.2 m after leaving beyond 0.4 m over 30 s, divided by 3. |
| 30 | Net clockwise turn over 10 s divided by 720°. |
| 31 | Displacement divided by path length over 10 s, zero below 0.05 m travel. |
