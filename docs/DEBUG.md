# Heuristic short-leg speed limitation

## Problem and scope

The user reports heuristic travel is slower than A* and D* Lite and suspects
0.25 m planner spacing. The user authorized longer safe heuristic legs, focused
checks and one ROS/Unity physical trial after reviewing the diagnosis and plan.

## Reproduction

Existing same-source speed-profile runs on the original warehouse layout recorded
heuristic at 310.600 s and 0.548 m/s peak, versus A* at 122.358 s and 1.731 m/s
and D* Lite at 122.187 s and 1.727 m/s. See
[verification](verification.md#smooth-speed-ceiling--implemented-and-accepted-2026-12-14).
These are single runs on the earlier layout, not a matched baseline for the
current rearranged course. The new acceptance trial passed on that course.

## Evidence and investigation

- `ROS1/package/config/navigation.yaml` sets heuristic `step_m: 0.25`.
- Before repair, `mapping/heuristic_planner.py:HeuristicPlanner.plan` returned one
  axial leg bounded by that step for forward and lateral movement.
- `control/motion_controller.py` finishes a ramped leg before selecting a new
  route and passes distance to its endpoint into `speed_profile.next_segment`.
- `control/speed_profile.py` makes each leg end at rest, with acceleration
  1 m/s² and braking 1.5 m/s². From rest, a 0.25 m leg permits a calculated
  peak of sqrt(1.2 × 0.25) = 0.548 m/s, matching the recorded peak.
- A*/D* Lite route geometry uses `mapping/grid_geometry.py:merge_straight_legs`;
  the shared 0.25 m occupancy resolution does not require stopping at every cell.

## Current conclusion

The short heuristic leg combined with braking to rest at every endpoint explains
its recorded speed cap. Grid resolution alone is not the cause. Route choices,
turns and holds can also affect total duration; this does not quantify their
individual contributions to the old total duration. New-layout timing is recorded
separately below.

## Repair

Implemented forward extension up to 4 m, matching the runtime grid planners'
local-goal radius. Each extension checks the whole loaded sweep against current
evidence and stops at blocked/unknown space or the destination. Lateral bypasses
remain short; opening/divergence exits can extend forward again. The shared
controller, speed ramps, fresh stopping-sweep approval and STOP protocol are
unchanged. A*/D* Lite sources and scene geometry are unchanged.

## Verification and continuation

107 focused Noetic tests passed (88 planner/clearance/controller/profile/execution/
launch checks, then 19 heuristic controller checks). ROS `/usr/bin/python3` NumPy
was verified as 1.17.4. Required Pyright reported zero errors/warnings.
`ROS1/build/milestone2/heuristic-long-legs/heuristic01/` records a Unity startup
exit before physical sampling; it is not a navigation result. The fresh retry
under `heuristic02/` passed recorder, physical and speed-profile acceptance:
167.494 s loaded duration, 88.700 m, 1.643 m/s executor peak, zero contacts,
detachment, multi-axis samples, underruns, rejections or profile violations,
stopped/empty arrival. Runtime/config/scene hashes matched; the scene is unchanged.
This is one accepted run on a changed layout, not a matched timing comparison.
Three affected Python files parsed; focused same-agent review found no further
issues. See [full trial results](verification.md#longer-safe-heuristic-legs--2026-12-14).
The previous assembly-transition investigation was resolved; its controller
boundary regression evidence remains recorded in [verification](verification.md).
