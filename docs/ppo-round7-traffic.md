# Round 7: PPO steering among moving obstacles

2026-12-23. Opt-in with `algorithm:=ppo ppo_contract:=traffic_v1`; model
`ROS1/package/models/ppo_traffic.onnx` (SHA-256 `51c2ccb2175be1bae81cdc4659db8b7f1ac6564a9a7bf3372472f40d49095035`).
Round 6 stays the default and is unchanged, as is the Move/Wait curriculum.

## What it adds to Round 6

Round 6 looks 2 m ahead, cannot tell a forklift from a wall and trained at 0.3-0.6 m/s with nothing
moving. Round 7 keeps the single turn action and trip memory, trains at 0.6-2.0 m/s, and sees:

- free travel in 16 directions up to 3 m, as the loaded sweep would approve it now;
- the same if every mover keeps its published velocity while the drone flies at its set speed;
- how long the drone could stay where it is (up to 3 s);
- the nearest mover's position and velocity.

ROS corrects predictions for snapshot age and queued motion. Movement approval, STOP, queue and
clearance rules are unchanged. A stop no longer clears the trip memory in this contract.
`ROS1/tests/test_ppo_traffic.py` compares the ROS inputs with Unity's training sensor on 40 real
`LocalVoxelCapture` snapshots (regenerate with `TrafficFixture.Run`).

## Training

ML-Agents on CPU, about 2,000-2,600 steps/s, in three stages. The later configs name their parent checkpoint.

| Stage | Config | Change | Kept checkpoint |
|---|---|---|---|
| 1 | `ppo_avoidance_round7.yaml` | from scratch, 48 m arenas | 5.0M of 8M |
| 2 | `ppo_avoidance_round7b.yaml` | 64 m arenas, buildings up to 46 m wide with one door | 5.0M of 5M |
| 3 | `ppo_avoidance_round7c.yaml` | more 1.5-2.0 m/s, more large oncoming forklifts, contact -4 instead of -2 | **2.0M of 5M** |

The code now holds stage 3's settings; earlier stages' differences are in the config comments. Movers
are up to 10 x 6 x 4.6 m, like the yard's 9.1 x 5.5 x 4.5 m forklift boxes, and hit a stopped drone.

## Live ROS/Unity runs

Windows host, Noetic in Docker, Unity batch mode, saved scene, default start and goal, both forklifts
active. Every run ended stopped at the goal with the package attached, an empty queue, no contact and
no command starvation.

| Model | Speed | Arrived | Recorded time | Distance |
|---|---|---|---|---|
| Stage 3 (shipped) | 2.0 m/s | 5 of 5 | 60.6-60.9 s | 116.9-117.5 m |
| Stage 3 (shipped) | 1.2 m/s | 2 of 2 | 98.5-98.6 s | 115.5-115.6 m |
| Stage 2 | 1.2 m/s | 3 of 3 | 97.4-97.6 s | 114.2-114.5 m |
| Stage 2 | 2.0 m/s | **0 of 3** | contact after 35 s | |

Stage 2 failed each time on the second forklift, near ROS (28, 111), which led to stage 3.
`live_trial.sh` records no goal, so `verify_warehouse.py` compares these traces with the old
destination and reports a 24 m goal error; the figures above use (34, 143.5, 2.8).

## Offline comparison

`fly_course.py` flies the real controller on the exported course: 100 random Warehouse A to B trips
(seed 6, not used for any choice), forklift speed and trigger timing varied per trip. "Hit" is contact
with a forklift; the rest did not arrive, mostly by passing Warehouse B's door.

| Planner | 1.2 m/s arrived | hit | 2.0 m/s arrived | hit |
|---|---|---|---|---|
| **PPO Round 7** | **95** | **1** | **90** | **1** |
| PPO Round 6 | 57 | 40 | 54 | 44 |
| Heuristic | 26 | 66 | 25 | 67 |
| D* Lite | 11 | 88 | 19 | 80 |
| A* | 10 | 88 | 19 | 80 |

At 1.6 m/s Round 7 arrived on 93 with no hits. The simulation omits ROS transport and rendering;
its Round 6 mission at 1.2 m/s took 105 s and 125.5 m against 107-108 s and 126-127 m recorded live.

## Limits

- Not collision-proof: 2 hits in 300 offline trips. It cannot wait, only turn, and movement is still
  refused once a mover is inside the safety margin.
- 5-9% of random trips miss Warehouse B's door, mostly for goals on its east side.
- Checkpoints were chosen on this course. Other layouts, other live routes, visible-Editor runs and
  native Noetic are untested.
- It relies on ideal obstacle velocity from Unity and assumes movers keep going straight.
