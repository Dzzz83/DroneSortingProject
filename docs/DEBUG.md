# Navigation investigations

## Loaded command starvation

The [failure table](PLAN.md#current-progress) identifies both rejected flights.
At sequences 1329 and 1640 Unity drained six segments to zero while the feedback
lock wait rose above 130 ms. ROS logged a hold then resumed after STOP. The
accepted yard PPO smoke kept refilling through its largest lock wait increase.
These traces establish the refill gap but do not identify the blocking work.

All three instrumented dynamic flights passed. In
`ROS1/build/refill-probe-01/dynamic-3/timing-03.json`, ingest took 62–68 ms
of controller CPU without a GC event. The first spike overlapped a 67.8 ms
feedback wait. The probe covered decoding and map updates together.
`refill-probe-01/verify.py` reuses the last grid at 1,119 sampled poses,
retaining a previous planner snapshot. Skipping the dense search map reduced
p99 ingest from 7.75 to 1.52 ms. Historical grids and host load differ.

A simulated 140 ms search-memory delay forced STOP in the original PPO
controller. The regression now refills with the new grid. PPO and Transformer
use current evidence and no longer build unused search memory. The probes
are removed. This eliminates one blocking operation but cannot establish
the source of the original 138–161 ms stalls. If they recur, separate JSON,
velocity decoding and array allocation timings in the next coupled trace.
Compare `refill-verify-01` against the [verification gates](PLAN.md#3-fix-and-verify).

## PPO entrance miss

The clear-doorway comparison's first original-course flight (A1) reached loaded
arrival but still detoured: 259.88 m / 132.63 s from first ROS Y=124 to south
entry, 368.31 m total. Evidence: `ROS1/build/ppo-clear-doorway-20261228/constant-A-1/`.
Post-run physical/speed checks pass; all original movers moved. No B flight ran.
The reorganized yard smoke passed the entrance on its first approach.
This workaround leaves the original detour unexplained.

### Current question

Frozen Round 7 (`traffic_v1`, 61 inputs) reaches Warehouse B but often passes
its south entrance and takes a long detour. The owner reports successful entry
before dynamic obstacles were added at that doorway. This is a hypothesis to
test, not a verified comparison with identical settings. The earlier clear-doorway comparison is closed. Keep the model unchanged and
`ppo_approach_wait:=false`; no waypoint or policy repair is part of that test.

### Supported evidence

- In the 30-trial paired benchmark, all six PPO routes exited A correctly but
  passed B near ROS Y 126.7 rather than entering at Y 131.4. They travelled
  another 163–243 m before entry. No PPO flight issued emergency commands.
  Round 7's local travel range is 3 m; the entrance was about 4.7 m farther
  along Y at first pass. Sensing/guidance involvement remains a hypothesis.
- A fresh constant 2 m/s baseline reproduced the miss: 326.36 m total travel,
  with another 185.04 m over 94.26 s after first pass before entry. All 1,540
  logged policy actions replayed exactly. Traffic-feature interventions had
  the strongest immediate steering effect near that crossing, but these can
  form unrealistic inputs and do not establish safe alternative trajectories.
- On the first westbound pass (planning anchor 31<X<37, 124≤Y<131.4,
  simulation time <100 s), A1 and the baseline had 30 and 31 mover-present
  decisions. Replacing only predicted directional travel with current travel
  shifted all 61 actions clockwise toward north. In A1 the nearest north ray
  averaged 2.81 m current versus 0.73 m predicted. The worker moved west at
  1.5 m/s while the longitudinal forklift was stationary. A1 turned sharply
  north near X=22 as the mover signal disappeared, already west of the door.
  See `ROS1/build/ppo-clear-doorway-20261228-v2/diagnosis/compare.py` and CSVs.
  Both full replays matched exactly. These are correlated decisions in two
  flights. The intervention cannot establish safe entry or prediction error.
- Traffic is not a complete explanation. In the revised trial, 96 approach
  decisions preceded the first nearby traffic input at call 641 (57.864 s),
  with no nearest mover and identical current/predicted travel. At call 590
  (52.497 s), heading was −175.2° while the goal bearing was 124.9°: PPO was
  already steering west. Earlier traffic may still have influenced the incoming
  path/history. The learned/input cause of that earlier choice is unresolved.
- The ordinary progress check only requires leaving a 0.5 m circle, so moving
  around the building avoids the stall timeout without establishing entry.

### Failed approach-wait experiment

Uncommitted `ppo_traffic.py` implements optional waiting and a retained local
steering target. `ppo_planner.py` preserves final-goal trail history and records
exact policy inputs; `motion_controller.py` logs detached decision/target
reviews. The mode changes steering targets, not movement authority, and remains
false by default. Its two constant-speed attempts failed; dynamic trials were
not started. No job remains running.

| Attempt | Total travel | Y 124 approach → entry | Outcome |
| --- | ---: | ---: | --- |
| Initial wait/target mode | 385.11 m | 262.39 m / 134.35 s | Long detour |
| Revised target lifecycle | 368.92 m | 262.65 m / 134.54 s | Long detour |

All these baseline/repair flights arrived loaded and ended stopped with empty
queues, without recorded contact, detachment or emergency commands. These
records do not establish minimum separation or autonomous pickup/delivery.
Do not compare the fresh baseline's first-pass distance directly with the table's
Y 124 approach metric; their starting boundaries differ.

Two source defects were reproduced and corrected: targets could be created
inside the 1 m arrival radius, and sampled travel could accept a target rejected
by continuous swept clearance. Regression coverage and 76 affected PPO tests
passed; typechecking and launch checks were clean. Those results did not
establish warehouse recovery; they are reused results, not newly run checks.

Remaining confirmed failures in the revised trial:

1. **Guidance never reached steering.** Targets appeared on 90 wait completions
   and zero steering completions. All ten removals were rejected sweeps; none
   was measured arrival. Two removals used the same grid but a changed anchor
   after STOP (queue tip → measured pose, shifts 0.2167/0.2123 m). The other
   eight involved new captures. Historical grids were not retained, so unknown
   versus actual occupied cells cannot be distinguished for those removals.
2. **Lost observation can release the wait.** Call 686 keeps the same physical
   pose and anchor but uses a new capture: static goal-ray travel drops to
   0.5 m, predicted travel is 0.25 m, and the target sweep fails. The wait
   requires at least 1 m static travel, so it becomes false. No replacement
   target exists; `approach_pending` is cleared and ordinary steering resumes.
   This is not proof that the traffic crossing cleared.
3. **Release and target thresholds conflict.** Call 861 waits without a target.
   At call 862, static and predicted travel both reach 1 m, releasing the wait.
   Selection requires a continuously clear target beyond 1.25 m. Selection
   fails and pending approach intention is erased. Later calls 865/866 report
   1.375/1.5 m static travel, but acquisition is no longer pending.

Fixing STOP anchoring alone would not address all three failures or the earlier
westward policy choice. The current course comparison deliberately excludes
this mode. If repair is revisited, distinguish route intention from temporarily
available targets and traffic clearance from lost observation; preserve fresh
loaded approval and independent stationary-threat recovery. Do not deploy a
hard-coded entrance or claim that changing the course repairs the policy.

### Evidence and limits

Present, ignored local evidence:

- `ROS1/build/dynamic-speed-20261227-2244/batch/`, experiment
  `341233cc-e05d-4db9-aeef-4b2b53a22d2e`.
- [Paired report](../ROS1/build/flight-review-ae57832/REPORT.md): routes, timings,
  policy samples and reproduction commands.
- `ROS1/build/ppo-entrance-coupled-20261228/baseline-constant-2mps/`: physical
  traces, exact `policy_review` inputs in `ros.log`, `entrance-replay.csv` and
  `feature-split.csv`. Parent scripts `replay.py` and `split.py` reproduce the
  offline analysis; full policy replay had zero action error.
- `ROS1/build/ppo-entrance-repair-20261228/constant-2mps/` and
  `ROS1/build/ppo-entrance-repair-v2-20261228/constant-2mps/`: failed-mode
  configurations, snapshots, physical traces, `entrance-score.json` and logs.
  The revised log includes per-call `approach_review` with removal reasons.
- `ROS1/build/ppo-entrance-review-20261228/`: synthetic probes. The simplified
  front-wall simulation did not reproduce the warehouse miss and is insufficient
  to select a repair.

These are small samples on one course with differing encounter timing. They
cannot establish traffic prediction accuracy or reliability. New conditions need
fresh runs and explicit scene/obstacle identities; do not reuse these failures as
matched clear-doorway evidence.

## Paired flight diagnosis

The occluded-sensing comparison at `ae57832` ran five planners, three repetitions,
constant 2 m/s versus dynamic ceiling 2 m/s: 27 loaded arrivals and three
Transformer timeouts. All 30 ended stopped with empty queues. No contact,
attachment loss in loaded travel, starvation or executor rejection was recorded.
The report linked above holds the completed measurements; remaining issues follow.

### Transformer stalls

All 271 sampled decisions in the three final hovers preferred and selected
stationary Wait before and after filtering. Constant failures near ROS
(25.2, 80.2) had no eligible forward moves at their headings; dynamic failure
near (36.5, 94.3) had all five eligible. Eligibility is not movement authorization.
`transformer.py` recovers when filtering a preferred opposite stationary turn
leaves Wait, but a preferred Wait bypasses that path. Intentional waiting pauses
the progress timer; the mission deadline bounds it. Input cause remains unknown.
Keep this separate from the repaired stationary-turn sign/lookup error. Use
`reviews.csv` and `timeline.csv` in the paired report directory if resumed.

### Dynamic speed

Dynamic minus constant mean arrival time was +11.85 s for A*, +11.12 s for
D* Lite, +5.03 s for heuristic and −6.02 s for PPO (three pairs each).
Transformer had only one matched arrival (+107.11 s). Visibility labels accounted
for about 68 s of below-ceiling loss across nine dynamic classical-planner
flights. Queue delay makes executing-segment attribution approximate; routes and
encounters also differed. Speed-aware route planning benefits remain unmeasured.
These are deferred observations, not the active clear-doorway task.

### Recovery and clearance

217 emergency commands formed 28 STOP-bounded sequences on 13 flights, all of
which arrived. Four sequences had no measurable displacement; most retreats
began near Y 112. Two downward doorway escapes returned to cruise altitude.
The batch lacks synchronized mover collider poses, full historical grids and
pedestrian trajectories. Minimum separation and collisions prevented are unknown;
zero recorded contacts is insufficient. Retain this limitation for future course
or safety comparisons.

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
Keep goals experimental; the selected clear-doorway comparison uses none.
Missing evidence: `ROS1/build/ppo-local-goals-20261227/` (`comparison.csv`, traces
and isolated Unity drivers).
