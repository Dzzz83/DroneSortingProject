# Heuristic avoidance: recover from stalled progress

Status: complete on 2026-12-06. One fresh rendered heuristic trial passed physical
pickup, carried travel, release and settled containment without reported contact.
A right-to-left switch after 30 seconds of no credited progress preceded successful
entry into Warehouse B. Mission time: 105.20 s; navigation time: 78.30 s; sampled
distance: 137.49 m, explicitly partial. ROS/detector are stopped; no second trial
was started. Evidence and limitations are recorded in `docs/verification.md`.

## Goal and context

Add a small recovery rule to the existing heuristic system: switch its bypass
preference from right to left, or left to right, after **30 seconds without
meaningful progress**. Retain clearance checks and precise package handling.

The first heuristic trial confirmed pickup and attached travel, then oscillated
outside Warehouse B without completing delivery. Right-latched actions were
observed, but right preference alone has not been established as the cause.
Evidence and the stopped-trial outcome are recorded in `docs/verification.md`.
This change is a recovery strategy to test, not a guarantee of completion.

## Required behavior

### Measure progress from physical feedback

- Use fresh Unity-reported position in ROS X/Y metres and the current horizontal
  destination. Do not use commanded position, accumulated path length or vertical
  motion as evidence of horizontal progress.
- At the start of a horizontal travel leg, record its distance to the destination
  as the credited best distance and start a no-progress timer.
- Credit progress only when the measured distance is at least **0.5 m smaller**
  than the last credited best distance. Update that distance and restart the timer.
  The 0.5 m threshold is the proposed initial value from the discussion.
- Small improvements accumulate against the same credited distance. For example,
  20.0 → 19.8 → 19.6 → 19.4 m credits progress at 19.4 m. Returning repeatedly
  between 20 and 22 m does not credit progress, however far the drone travels.
- Use explicit elapsed seconds with an injectable clock for deterministic tests.
  Observe only active horizontal heuristic travel with fresh required feedback.
  Suspend timing across inactive/invalid-feedback intervals so resuming does not
  count an unrelated pause as a stalled avoidance attempt. Never credit stale data.
  A clearance-induced hold with valid feedback still counts as active travel time;
  otherwise a blocked preferred side could prevent the next recovery switch.

### Alternate preferences after 30 seconds

- Start a new travel leg with right preference, preserving the existing initial
  choice and safe alternative behavior.
- After 30 eligible seconds without credited progress, flip the preference once,
  clear the current bypass latch/opening measurement and restart the timer.
- Preserve the credited best distance across switches. Retracing the same area
  must not repeatedly reset the progress timer.
- If another 30 eligible seconds pass without progress, flip again. Support both
  right → left and left → right; do not switch every controller tick after expiry.
- A preference is not permission to move. Check the newly preferred side before
  attempting that bypass. If it is blocked and the front is blocked, hold rather
  than immediately undoing the recovery by choosing the previous side. If both
  sides are blocked, hold. Fresh feedback and existing clearance gates still apply.
- If the front is clear, normal forward movement remains available. A successful
  opening or ordinary divergence reset may clear the bypass latch but must not
  erase recovery preference or progress history for the same travel leg.
- Reset preference, progress and timers for a new destination/leg or course reset.
  Ignore routine repeated target messages. Pickup, lift, descent, lowering,
  settling, terminal states and depth navigation must not trigger this recovery.

## Implementation plan

1. Inspect existing callers and resets before editing. Keep movement command
   ownership in `control/motion_controller.py`, position stepping in
   `control/position_navigation.py`, and bypass decisions in
   `control/heuristic_avoidance.py`.
2. Pass the physical position and explicit timing information through the current
   controller/navigation boundary. Keep commanded position for movement stepping.
   Track progress at the physical-feedback boundary rather than introducing ROS
   dependencies into the heuristic decision code.
3. Separate clearing an individual bypass from resetting a complete travel leg.
   The current heuristic calls `reset()` for blocked sides, divergence and completed
   openings; those paths must not accidentally restore right preference or restart
   the 30-second timer. Keep state and responsibilities explicit without adding a
   generic recovery framework.
4. Integrate the preference switch with existing side selection and clearance
   checks. Add concise event logs containing the old/new preference, elapsed
   no-progress time, credited/current distances and physical position. Avoid
   per-tick log noise.
5. Update operational/architecture notes for the new rule and its limits. Keep
   recorded trial results separate from intended behavior; leave scene geometry,
   speeds, detector settings and depth planner limits unchanged.

## Focused verification

Extend `test_heuristic_avoidance.py`, `test_position_navigation.py` and
`test_control_loop.py` where each responsibility is exercised. Use controlled
positions and time rather than wall-clock sleeps. Cover:

- No switch before 30 seconds; one switch at the threshold; the reverse switch
  after another full interval; no repeated switches on adjacent ticks.
- Stationary and oscillating traces; cumulative sub-threshold improvements;
  exactly 0.5 m progress; progress before timeout restarting the timer.
- Physical feedback contradicting advancing commands: commands alone must not
  count as progress. Returning over old ground after switching must not count.
- Newly preferred side blocked, both sides blocked, and front clear: recovery
  cannot bypass clearance or force movement into an obstacle.
- Internal bypass clears retaining recovery state; genuine target/leg/reset
  changes clearing it; repeated target messages retaining it.
- Missing/stale feedback, inactive phases, vertical-only travel and resumed
  horizontal travel; a clearance-induced hold still reaching the 30-second switch.
  Depth and precise positioning retain their behavior.

Run affected tests in the configured Noetic environment and
`bash ROS1/scripts/run_typecheck.sh` after Python changes. Perform one focused
self-review, inspect any fixes and rerun only invalidated checks. Preserve existing
user changes and remove disposable instrumentation.

## Later physical validation

Do not run the demo as part of writing this plan. Physical validation requires a
later execution request. When requested, start a fresh heuristic launcher/Play
session on the unchanged scene with dashboard and passive physical observation:

```bash
bash ROS1/scripts/run_demo.sh --course-delivery --avoidance heuristic --dashboard
```

Record actual poses, switch events, sensor readings, attachment/contact state and
metrics. Check whether a switch breaks the Warehouse B oscillation. Stop on contact,
mission failure or unsafe behavior; bound the trial and preserve evidence before
restarting. Do not claim this change fixes the stall until observed.

Implementation acceptance requires passing focused checks and accurate documented
behavior. Physical acceptance additionally requires real pickup, retained attachment
through carry, no observed/reported contact, release and settled containment in B,
with matching mission/dashboard identity and outcome. Label partial distance honestly.
Stop after the first verified physical success; report unresolved limitations if
recovery still fails. No scene redesign, matched depth trial, commit or push is
included. Compare systems using measured results, without assuming the winner.
