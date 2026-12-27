# Handoff — milestone3

## Current state

Stay on `milestone3` at `cbc3e89`. The Round 6 removal and documentation
changes are **uncommitted**. Preserve the working tree, including the user's
[Round 7 launch command](../README.md#run). No merge, commit or push was
performed. The user requested a diagnosis of two failing tests and a
documentation update. Await direction before changing tests or merging.

Round 7 (`traffic_v1`) is the current PPO default. The Round 6 runtime,
weights, training configuration and standalone Unity demo are removed.
Preserve Round 7, shared Move/Wait support, existing training runs and source
snapshots. Keep the [recovery review gates](PLAN_A.md) and
[ROS–Unity contracts](ARCHITECTURE.md#data-flow-and-essential-contracts).

## Verification and open tests

Unity compilation, ROS typecheck, 82 affected Noetic tests and PPO dashboard
checks passed. The full ROS suite passed 497 of 499 tests. Both failures
reproduced on unmodified `cbc3e89`. No coupled mission verified Round 7
against Forklift 2 after the cleanup.

Both failures are inherited by `HeuristicControllerTests` in
[test_occupancy_controller.py](../ROS1/tests/test_occupancy_controller.py).
The [controller](../ROS1/package/python/drone_sorting/control/motion_controller.py)
replans clear heuristic routes at age ≥ 0.25 s. The diagonal/reversal test
leaves the plan timestamp unset. The route-retention test supplies a
one-second-old plan. Replanning replaces the injected route and mock planner.
Both tests passed at 240 ms and failed at 250 ms in memory. If asked to fix
them, use fresh heuristic routes and test the threshold separately. Preserve
A* and D* Lite coverage.

## Pending integration

[PR #22](https://github.com/Dzzz83/DroneSortingProject/pull/22) from
`feat/milestone2` into `milestone3` is open with conflicts. The previous
inspection compared `3a808bb` against `cbc3e89` before local cleanup. Recheck
the merge against the current work before resolving it.

- Keep the milestone3 README. Combine the launch tests for Round 7 defaults,
  visualization and incoming transformer weights.
- Prioritize the incoming `history_v1` transformer while retaining Round 7.
  Round 8 experiments are separate. The incoming loader lacks the
  `inspect_distribution` keyword passed by `PpoPlanner`, even when visualization
  is disabled. Transformer direction telemetry remains unsupported.
- Adapt the incoming `CourseVoxelDump.cs` exporter to per-obstacle
  `prediction.leadSeconds`. Check offline simulation against Unity's early
  starts and fallback triggers. Preserve live forklift and pedestrian behavior.
