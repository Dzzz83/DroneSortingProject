# PPO Round 8: the warehouse's timed traffic

**Decision (2026-12-25):** retrain PPO first, then build a teacher and a transformer. This covers the first part;
the second gets its own design once Round 8's results are in.

## Why

Round 7 trained on trucks that drive straight at up to 2 m/s. Since `7e608e5` the scene's trucks reach 2.5 m/s, turn
into the lane and time themselves to meet the drone. On the mission route Round 7 is hit by the second truck at
1.2 m/s, arrives at 1.4 m/s and gets lost by Warehouse B at 2.0 m/s.

## Approaches

| Option | For | Against |
|---|---|---|
| **Retrain the same network (picked)** | Same 61 inputs and ROS contract; quick to compare | No history, still cannot wait |
| Teacher, then transformer (next) | History can reveal a turning truck; can learn to wait | Needs a teacher and its own training loop |
| Clone A* or D* Lite (rejected) | No teacher to build | They are hit at 1.2 and 1.4 m/s |

## What changes

- Training traffic: lanes timed to the drone's arrival, both directions, up to 2.6 m/s; quarter-turn trucks; people who
  walk, creep or stand. A third stays as Round 7 had it. Speeds are practised more evenly over 0.6-2.0 m/s.
- `fly_course.py` and `CourseVoxelDump` follow the scene's current rules, including the turn and the worker.
- Inputs, action, network and ROS code stay the same, so `ppo_contract:=traffic_v1` runs the new model.

## Done when

- Round 8 beats Round 7 on random trips and on the mission at 1.2, 1.4 and 2.0 m/s, on seeds not used to choose it.
- It then flies the live ROS and Unity scene at those speeds.
- If it does not beat Round 7, Round 7's model stays and the result is recorded.

## Known limit of the scene

While the second truck stands at its start (30.5, 124), the loaded drone has no way into Warehouse B. It only leaves
if the drone approaches inside its lane (about x 32-46). A drone that passes farther east finds the door shut and
would have to fly back south of the truck's lane (Y 120) and approach again.

## What training showed (2026-12-26)

Six million steps (`avoid_ppo_08`), six checkpoints compared on 10 random trips per speed (seed 72); 5.0M was picked.
On those trips it was hit once in 30 against Round 7's six, but both arrived 11 times. With the second truck
removed, Round 8 arrived 25 times and Round 7 17.

The remaining failures share one pattern: the drone reaches Warehouse B's door while the second truck still
blocks it, turns away and does not return. The policy cannot wait and sees only the present, so it cannot tell a
door that is about to open from a wall. On about a third of the trips the truck never leaves at all.

## Final result: Round 7 stays

Offline, on trips not used to pick the checkpoint (random seed 80, mission seed 81). Arrived, then hit by a truck:

| Speed | Round 7 random (60) | Round 8 random (60) | Round 7 mission (10) | Round 8 mission (10) |
|---|---|---|---|---|
| 1.2 m/s | 7, 12 hit | 22, 10 hit | 0, 10 hit | 1, 0 hit |
| 1.4 m/s | 32, 8 hit | 22, 6 hit | 10, 0 hit | 1, 0 hit |
| 2.0 m/s | 29, 4 hit | 28, 1 hit | 2, 0 hit | 3, 0 hit |
| Total | 68 of 180, 24 hit | 72 of 180, 17 hit | 12 of 30, 10 hit | 5 of 30, 0 hit |

With the second truck removed, Round 8 arrived on 50 of 72 trips and Round 7 on 29 (first 24 trips of seed 80 per speed).
Round 8 avoids traffic better but does not reach the goal more often, and it loses the 1.4 m/s mission that Round 7
flies. It was therefore not installed and not flown live. Seeds 70-73, 80 and 81 are now used.
