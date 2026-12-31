# Navigation investigations

Evidence paths below are relative to the ignored local `ROS1/build/` directory
unless otherwise specified. A fresh clone will lack these records.

## Benchmark motion failures

The [baseline](PLAN.md#original-four-planner-benchmark) had three physical
arrivals with strict motion failures. In the original workspace, compare
`customer-dynamic-01/report/work/audit.json` with each session's
`observations.jsonl` and `physical.jsonl`. Heuristic 1 had ten late moves,
three expirations and two drains. D* Lite 2 exposed the final invalid chain
after the preceding time rejection in replay. A* 3 expired queue head 4557.
Only these flights had trajectory simulation gaps over 80 ms. This does
not identify what stalled the original host.

Under `timing-probe-WlF2Af/after/timing.txt`, a deliberate main-thread
pause held command 3303 for 184 ms after socket read. Frame 2565 rejected it
then processed STOP 3304. The old sampled recorder saw only STOP. The
earlier 37 passes cannot exclude hidden rejections. Do not rescore them.

On new runs compare rejection timestamps, queue duration and feedback gaps
against host counters and frame samples. Investigate the first rejection
before attributing a downstream chain error to a planner. A simultaneous
report capture overlapped Heuristic 1 only. Keep CPU contention, collection
pauses and recorder overhead as hypotheses pending matched measurements.

## PPO entrance miss

Frozen Round 7 (`traffic_v1`) passed Warehouse B on all six original-course
PPO flights in `dynamic-speed-20261227-2244/batch/`. The drone travelled
another 163–243 m before entry. Leaving the 0.5 m progress circle avoids the
stall timeout even when the drone is moving around the building.

All six PPO flights on the reorganized course in `refill-verify-01/` entered
the south opening after about 18 m from ROS Y=124. The automated perimeter
screen flagged them because they started that approach near X=45, outside
its X≤43 threshold. Physical traces show first entry near X=33.8 at Y=131.4.
Changing the layout also changes the approach, so this does not isolate
which obstacle or policy input caused the original detour.

### Evidence for a future diagnosis

- All planners receive the same occluded occupancy grid. PPO's 3 m directional
  travel feature is a policy input. Its role in the miss remains unproven.
- Replacing predicted travel with current travel shifted all 61 sampled
  westbound decisions toward north across two exact policy replays.
  These substitutions cannot establish safe alternative routes. See
  `ppo-clear-doorway-20261228-v2/diagnosis/compare.py` and its CSVs.
- In the revised approach-wait trial, PPO was already heading west at call 590,
  before nearby traffic appeared at call 641. Earlier route history may matter.
  Compare the incoming heading, goal bearing and traffic inputs before first
  approach if investigating further.
- Both optional approach-wait trials detoured. The revised target appeared on
  90 wait completions and no steering completions. All ten removals followed
  rejected sweeps, including two after STOP changed the anchor. Call 686 lost
  observed clearance and released the wait. Call 862 released at 1 m of travel
  while target selection required more than 1.25 m. See `approach_review` in
  `ppo-entrance-repair-v2-20261228/constant-2mps/ros.log`. Historical occupancy
  grids were unavailable. Keep the mode disabled for comparison.

If revisiting guidance, distinguish lost observation from cleared traffic.
Record synchronized grids and mover poses. Preserve fresh loaded clearance
and avoid hard-coded entrance coordinates.

## Transformer stalls

Three flights timed out in the original paired benchmark. All 271 sampled
final-hover decisions preferred Wait before and after filtering. The two
constant-speed failures had no eligible forward moves. The dynamic failure
had five. A preferred Wait bypasses stationary-turn recovery in
`transformer.py` and pauses the progress timer until the mission deadline.
The input cause remains unknown. See `flight-review-ae57832/reviews.csv`
and `timeline.csv`.

## Separate paused Move/Wait v2 investigation

These findings concern the frozen 400,030-step Move/Wait v2 policy and its
training, not warehouse Round 7. Resume only within [PLAN_A](PLAN_A.md); stages
3–6 and holdouts remain paused. The older local evidence directories listed
below are **absent from this checkout**. Their results are retained as documented
findings, not newly verified measurements; recover the evidence before replaying
or extending them.

### Critic and directional recovery

Experiment 0 control chunks (seeds 21/22, parent 200,019) used
`correct_value_key=false`. Every saved `loss_old_value` equalled its target,
so the clipped value-loss term could not win. Substituting the saved rollout
estimate changed mean loss by +8.42%/+5.57% and affected local prediction
derivatives. The overwrite occurred after GAE; it did not replace the baseline
used to compute those advantages. Treatment wiring and separate-key preservation
were checked offline, but no treatment training or navigation benefit was
verified. The critic defect's causal role in steering bias remains unknown.

438/442 sampled motion releases turned right, including 282 in flights ending
in timeout. At the final checkpoint all 97 blocked first responses turned right;
critic estimates exceeded realized remaining returns at all 27 sampled timeout
responses. Outcomes improved to 188/200 static arrivals but failed the per-seed
gates in PLAN_A. Restored translation is not sustained route recovery.

Physical mirrored fixtures at 1.6 m/s reproduced leftward drift while turning
clockwise: left opening arrived at decision 302; right opening timed out at
300 s with about 87 net turns. Projection/history checks agreed with ROS;
changing only the first turn did not rescue the right-hand route. Right-side
training exposure existed, but few full-arena examples forced one side.
Neither exposure counts nor outcome-conditioned credit comparisons identify
the original cause. Preserve paired detours and open steering as regression
criteria; do not assume stronger penalties or critic correction will help.

Missing local evidence roots: `ROS1/build/recovery-campaign/control-0-cpu-load-02/`,
`ROS1/build/ppo-steering-review-20261227/` and
`ROS1/build/ppo-detours-20261227/`. Use existing diagnostic/control tools under
`Training/ppo_avoidance/` and PLAN_A if the investigation is resumed.

## Navigation efficiency review

The separate matched Move/Wait v2 deterministic panels showed blocked arrivals
improving from 76/98 at 300,034 steps to 85/97 at 400,030, while final blocked
median/p90 path ratios were 1.71/3.48 and time ratios 2.17/4.81. All timeouts
resumed translation; many repeatedly revisited positions. Of 69 common blocked
arrivals, only 23 paths shortened. Open flights remained efficient overall,
with occasional excessive turning. More arrivals did not establish efficient
recovery. Proposed paired progress and open-flight regression criteria remain
in PLAN_A. Missing evidence: `ROS1/build/ppo-efficiency-20261227/` (`trips.csv`,
`summary.csv` and replay/measurement scripts).

## Frozen PPO with local goals

A separate frozen Move/Wait v2 trial with 1 m intermediate handoffs rescued one
timeout and lost one arrival across six selected static trips. A 0.15 m handoff
caused circling even in open space. The right-opening fixture still failed after
reaching a corner, so reaching an intermediate target did not establish ability
to follow the next leg. The adapter changed bearing/range while preserving
final-goal history; it did not use ROS map memory or continuous replanning.
This small static trial cannot predict Round 7's dynamic warehouse performance.
Keep local goals experimental.
Missing evidence: `ROS1/build/ppo-local-goals-20261227/` (`comparison.csv`, traces
and isolated Unity drivers).
