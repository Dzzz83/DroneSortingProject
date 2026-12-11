# Choosing the warehouse drone's sensing freshness budget

## Answer and scope

**The final value should be derived from the maneuver, available observed space,
speed and measured stopping response. The evidence does not yet justify replacing
500 ms with another specific value.** Retain 500 ms as the provisional existing
contract while its safety basis is established. Do not raise it merely to accept
the 544.2 ms outlier. A smaller value can reduce travel on aging information, but
can also make this pipeline unable to sustain movement; tightening a parameter
does not make observations arrive sooner.

The user initially mentioned 5 ms as an example, then clarified that the question
is whether **another value** would be more appropriate. This report evaluates the
selection method and alternatives, rather than treating 5 ms as a proposed target.
The configured value is **0.5 seconds = 500 milliseconds**, not 0.5 ms.

This is research and source inspection for ROS 1 Noetic and Unity 6000.6.0f1 in
the current checkout. No runtime experiment, configuration change, performance
repair or acceptance-policy change was performed. The original unfinished
[plan](https://github.com/Dzzz83/DroneSortingProject/blob/b73021d03c89b1c15eeaf442f1bdcd3e4380ea5e/docs/PLAN.md) and the [refactoring timing gate](../REFACTOR_PLAN.md) remain intact.

## What the project currently measures

| Quantity | Current setting or behavior | Meaning |
| --- | --- | --- |
| Observation-age cap | 500 ms | Age of acquisition supporting current approval, checked separately from plan age |
| Plan-age cap | 350 ms | Age of the generated path/status |
| Map evidence lifetime | 6 seconds in the delivery profile | How long individual occupied/free evidence can remain in the local map |
| LiDAR capture scheduling | One sector every 100 ms; four sectors | Nominal revisit of a particular sector about 400 ms, before frame stalls |
| Navigation camera scheduling | 200 ms | Package-clearance depth capture interval; package RGB capture has its own schedule |
| Mapping update rate | 8 Hz | Nominal worker cadence, 125 ms; processing can overrun it |
| Reference physics step | 5 ms | Numerical dynamics/control stepping; a different requirement from obstacle freshness |

These are source-inspected settings, not measured timing guarantees. See
[delivery configuration](../../ROS1/package/config/course_delivery_depth.yaml),
[path follower](../../ROS1/package/python/drone_sorting/control/depth_follower.py),
[LiDAR scheduler](../../Unity/Assets/Scripts/Sensors/FixedLidar.cs),
[camera scheduler](../../Unity/Assets/Scripts/ROS/DroneCameraPublisher.cs),
[mapping worker](../../ROS1/package/python/drone_sorting/mapping/live_mapping.py)
and [reference flight settings](../../Unity/Assets/Settings/Flight/Resources/ReferenceFlight.asset).

The fixed-sensor aggregate timestamp is the older of the latest successfully
integrated **camera and LiDAR stream** timestamps. It is not the oldest observation
of every LiDAR sector or every cell used by the route. Individual map cells retain
their own finite evidence history. Thus, a passing 500 ms aggregate age does not
establish that the whole intended travel/turn/stop region was seen within 500 ms.
Changing that one number cannot establish this missing regional guarantee.
[Input timestamp aggregation](../../ROS1/package/python/drone_sorting/mapping/fixed_sensors.py),
[map evidence aging](../../ROS1/package/python/drone_sorting/mapping/depth_map.py).

This does not mean every static-map cell must always be younger than the same
cap. Historical geometry can remain useful under explicit static-world and pose
assumptions. The missing decision is which recent observations and historical
evidence are sufficient for the particular maneuver, including possible unseen
changes. That policy needs validation alongside the numeric limit.

Freshness also differs from inter-message timing: frequent publication can carry
old observations. ROS 2's design distinguishes a deadline between messages from
a lifespan measured from a sample's timestamp. This is useful terminology here;
the project uses ROS 1 and implements its own application checks.
[ROS QoS design, Deadline and Lifespan](https://design.ros2.org/articles/qos_deadline_liveliness_lifespan.html).

## What external evidence supports

**Latency, range and maneuver capability must be assessed together.** Falanga,
Kim and Scaramuzza's accepted 2019 research analyzes this relationship and reports
quadrotor event-camera experiments. Its main model assumes planar maneuvers,
static obstacles, idealized sensing and known dynamics, with fixed longitudinal
speed and lateral avoidance. It supports the design principle, not a numerical
deadline for our large aircraft with a rigid load, uncertain coverage and braking
policy. I inspected the manuscript's formulation, assumptions and latency
analysis; I did not independently reproduce its experiments.
[How Fast is Too Fast?, sections I-C and II](https://rpg.ifi.uzh.ch/docs/RAL19_Falanga.pdf).

**500 ms has a practical precedent, but not a transferable safety proof.** PX4
v1.16 documents stopping horizontal velocity requests after 0.5 seconds without
range data. It separately accounts for sensor and velocity-tracking delay and
requires vehicle-specific tuning. Its documentation reports external vision delay
up to 0.2 seconds and typical tracking delays of 0.1–0.5 seconds. These are PX4
guidance, not measurements of our simulator; its range-data-loss timeout is also
not identical to our acquisition-age check.
[PX4 collision prevention, Range Data Loss and Delay Tuning](https://docs.px4.io/v1.16/en/computer_vision/collision_prevention).

**Other stacks expose different configurable timeouts.** Nav2's rolling collision
monitor documentation allows per-source validity timeouts and separates them from
time-to-collision prediction. This illustrates distinct policies rather than a
reason to copy its defaults. It concerns a different ROS 2 navigation stack and
does not validate aerial stopping behavior.
[Nav2 collision monitor parameters](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/).

These sources agree on coupling timing with motion and sensing. None establishes
one universal optimum. Faster sensing remains valuable for higher speeds or
moving hazards; that does not imply that a millisecond-scale cap is appropriate
for the current slower, sequential sensing pipeline.

## How to derive a defensible value

For an initial **static-obstacle, bounded-speed** screening calculation, define:

- `D`: observed clear travel distance from the front of the full assembly's swept
  envelope at acquisition, along the proposed maneuver. This is not nominal sensor
  range, map radius or distance from the drone root.
- `v`: conservative speed bound during the response interval.
- `A`: maximum age of the relevant observation when the execution decision is made.
- `L`: remaining bounded delay from that decision until the braking response
  represented by `B` begins, including scheduling/transport and the applicable
  failure/expiry path.
- `B`: conservative stopping-distance allowance for the speed, load and attitude,
  with a clearly defined measurement start.
- `M`: remaining geometry, localization, tracking and measurement uncertainty margin.

Require, as a screening condition:

```text
D >= v * (A + L) + B + M
A_allowed <= (D - B - M) / v - L       for v > 0
```

This is an engineering derivation for this report, consistent with the existing
[sensing research's stopping screen](warehouse-drone-sensing.md#acceptance-and-useful-measurements)
and the [original plan's motion/stop envelope requirement](https://github.com/Dzzz83/DroneSortingProject/blob/b73021d03c89b1c15eeaf442f1bdcd3e4380ea5e/docs/PLAN.md).
It is not a certified bound. Do not count a delay twice if it is already inside
the measured stopping distance. If speed can grow during the interval, use an
appropriate acceleration bound or measured worst-case displacement instead of
`v * time`. Yaw and vertical/manipulation maneuvers need their own swept-volume
and abort analysis. At zero speed, this division cannot set a deadline; restart
still needs usable fresh coverage. Moving obstacles require relative motion and
prediction/avoidance assumptions beyond this static screen.

The operational cap must meet **both** conditions:

1. It is no larger than the allowance justified by clearance and dynamics.
2. The required regions can actually be observed and processed frequently enough
   to keep that cap satisfied while moving, with reserve for jitter and execution.

If those conditions have no overlap, reduce speed, increase useful coverage/rate,
reduce processing delay, or require stop-and-observe behavior. Raising the cap to
match slow processing is justified only if the physical allowance permits it.

### Example showing why the answer can change

Historical clear-bench results report a maximum observed braking distance of
1.927 m at the 2 m/s speed setting. This is **not a guaranteed bound**, and achieved
speed was slightly below the setting. For illustration only, use that distance,
`v = 2 m/s`, assumed remaining delay `L = 0.10 s`, and assumed extra margin
`M = 0.25 m`:

| Assumed usable clear distance `D` | Calculated age allowance | Consequence in this illustration |
| --- | --- | --- |
| 3 m | 312 ms | 500 ms would exceed the allowance; 250 ms could be investigated |
| 4 m | 812 ms | 500 ms fits this simplified calculation; increasing it is not necessary |

These inputs do not authorize either maneuver. The actual safe value could be
lower after loaded/attitude uncertainty, disturbed flight and failure delays are
bounded. This example demonstrates the selection method, not a recommended
312 ms threshold. [Recorded braking conditions and limitations](../verification.md#reference-flight-physics).

## Comparing candidate values

The displacement column is simply `2 m/s * age`; it excludes braking and all
remaining delay. The assessment is engineering judgment based on current source
rates and retained verification, not a local comparison experiment.

| Candidate cap | Travel during that age at 2 m/s | Assessment for this project |
| --- | --- | --- |
| 5 ms | 0.01 m | Incompatible with sustained use of the present source/cadence design; would require a substantially different pipeline or stop-and-observe operation |
| 100 ms | 0.20 m | Below the navigation camera's nominal interval and far below sector revisit; not justified as a global moving-readiness requirement today |
| 250 ms | 0.50 m | Useful tighter experimental candidate if clearance demands it; current logs do not establish sustained compliance, and whole-surround revisit is slower |
| 350 ms | 0.70 m | Another experimental candidate; matching the existing plan-age number would not itself justify this observation-age cap |
| 500 ms | 1.00 m | Retain provisionally; compatible with the general scale of current scheduling, but one retained timing failure and no complete safety derivation |
| 600 ms or more | 1.20 m or more | Might be defensible at lower speed or greater proven clearance, but not justified merely by the 544.2 ms outlier |

A fresh sensor result can theoretically arrive inside a short cap even when its
interval is longer. The problem is maintaining usable coverage **between** such
arrivals, not a claim that every individual short-latency capture is impossible.

## Recommendation and remaining evidence

Keep 500 ms unchanged for the existing refactoring comparison. The retained
2,156 map/publication pairs include a 544.2 ms sample; the strict timing gate stays
open. This finite run does not establish a worst-case bound or a probability of
failure. The two passing baseline comparisons do not settle regression attribution.
No new logs were collected for this research.
[Current verification evidence](../verification.md#refactoring-checkpoint--2026-12-10).

For the unfinished sensor study, derive an admission cap for the selected speed,
load and maneuver using region-specific evidence and a reserved stop corridor.
That may justify a lower cap, a speed-dependent cap, or a larger cap for a slower
operation. A fixed conservative cap can be preferable initially if it covers all
admitted conditions and is easier to verify. An adaptive cap introduces additional
implementation and validation responsibilities; this report does not select it.

Before choosing a replacement number, the focused missing evidence is:

1. Acquisition-to-use age and maximum revisit gap for the actual travel/turn/stop
   region, including missing/occluded sectors and the complete sensor workload.
2. Remaining control/transport/expiry delay and a consistent clock basis. Unity
   capture stamps use UTC; confirm ROS timing alignment and account for clock
   errors when measuring age across systems.
3. A conservative stopping/abort envelope at the admitted speeds for both load
   states, including attitude, tracking error and relevant disturbances.
4. Checks at the selected expiry boundary and during source loss/stalls, verifying
   physical stopping inside reserved clear space, plus sustained movement availability.

The current physics bench is not sensor-admitted autonomous flight. Its own intent
and command lifetimes must remain distinct from navigation evidence age. The
legacy approved-trajectory encoder also contains a separate 500 ms observation
limit: a future parameter change must align all relevant consumers, not edit YAML
alone. These are implementation implications, not authorized changes.
[Bench protocol](../physics-flight.md#bench-protocol),
[trajectory approval deadlines](../../ROS1/package/python/drone_sorting/control/approved_trajectory.py),
[UTC capture stamps](../../Unity/Assets/Scripts/ROS/DroneCameraMessages.cs).

## Sources and research metadata

Primary external material inspected: the Falanga et al. accepted manuscript,
versioned PX4 v1.16 collision-prevention guidance, ROS QoS design, and Nav2 rolling
collision-monitor documentation. They supply analysis and contrasting design
precedents, not independent validation of this project. Existing
[warehouse sensing research](warehouse-drone-sensing.md) provided the earlier
literature lead and static stopping screen. Local code and recorded verification
establish current behavior and historical measurements respectively.

Initially researched: 2026-12-10. No hardware testing, independent paper replication,
full mission rerun, or new timing/braking experiment was performed. An exact
replacement freshness cap remains unresolved pending the measurements above.
