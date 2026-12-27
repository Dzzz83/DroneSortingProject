# Handoff — milestone3

## Current state

The local merge of [PR #22](https://github.com/Dzzz83/DroneSortingProject/pull/22)
includes `feat/milestone2` at `3a808bb` and the local Round 6 removal and test
cleanup at `8d49a1d`. No push was requested. Keep the user's milestone3 README.
Preserve the [ROS–Unity contracts](ARCHITECTURE.md#data-flow-and-essential-contracts)
and [recovery review gates](PLAN_A.md).

Round 7 (`traffic_v1`) remains the PPO default at 1.6 m/s. Shared Move/Wait
is retained. The imitation-trained transformer currently uses
`algorithm:=ppo ppo_contract:=history_v1` with a 1.4 m/s default and a
1.2–2.0 m/s range. Its two ONNX files share the `ppo_history` prefix.
PPO direction telemetry is disabled for this model. The Round 8 experiment
is separate and has no shipped model.

## Follow-up

The user wants to separate the transformer from PPO later. Keep the current
launch interface until that work is requested. See the
[planner](../ROS1/package/python/drone_sorting/mapping/ppo_history.py) and
[training report](superpowers/specs/2026-12-26-student-design.md).

The merged scene still needs a coupled ROS–Unity run before making live
performance claims. The [exporter](../Unity/Assets/PPO/Editor/CourseVoxelDump.cs)
uses per-obstacle lead times. The [offline simulator](../Training/ppo_avoidance/fly_course.py)
does not reproduce all Unity early-start and fallback triggers. Verify actual
forklift and pedestrian behavior, contact, package attachment and final pose
independently of offline arrivals.
