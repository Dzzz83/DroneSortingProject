# PPO Round 9: the traffic and map of 2026-12-27

**Result:** offline, Round 9 beats Rounds 7 and 8 on the current course. It has not been flown live and is not
installed; `ROS1/package/models/ppo_traffic.onnx` is still Round 7, which the paired benchmark needs unchanged.

## What changed

- Traffic follows the scene's new rules: early arrivals, a fixed first speed for the second truck, one speed
  correction, and a worker at a constant 1.5 m/s (`TrafficScenario`, `fly_course.py`).
- Half the 36 training arenas fly the exported warehouse map with its own traffic (`MissionLayout`,
  `PPO_MISSION_ARENAS=18`); half of those trips vary its pace and warning. The rest keep random layouts.
- Network, 61 inputs, action and ROS code are unchanged, so `ppo_contract:=traffic_v1` can run the model.
- Offline flights now hide occluded cells with the team's own `VoxelVisibility.cs` and support the dynamic profile.

## Is the simulator right?

With the traffic rules of the team's live Round 7 flights, four offline constant-speed flights all arrived, in
62.6-62.9 s over 124.9-125.5 m. The retests in DEBUG.md took 62.3 s over 124.3-124.4 m. Round 7's poor results below
therefore come from today's traffic: with it, two of the same four starts left the map. In one traced flight the
worker's new timing alone was enough to cause that.

A flight that leaves the exported map counts as not arrived. Live, one such flight came back, after 143 s.

## Training

Started from Round 8's 5.0M checkpoint, 6M steps (`avoid_ppo_09c`). Two earlier starts were stopped by a bug in the
new map arenas: the map's boxes and the rounded safety box share cell edges, and PhysX sometimes counted touching faces
as an overlap. A drone could then be refused every move for the rest of the trip, about -240 reward against -4 for a
crash. The boxes are now 1 cm smaller per side. Trips pinned by a parked vehicle also end after 5 s.

Eight checkpoints were compared on seeds 300 (random) and 301 (mission); 1.0M was picked with 65 of 88. Later ones did
worse on random trips at 2.0 m/s, down to 15 of 32 at 6.0M, though 6.0M was not hit at 1.2 m/s.

## Final test

Seeds 310 and 311, flown once, not used for any choice. Arrived, then hit:

| Speed | R7 random (30) | R8 random (30) | R9 random (30) | R7 mission (8) | R8 mission (8) | R9 mission (8) |
|---|---|---|---|---|---|---|
| 1.2 constant | 4, 10 hit | 1, 10 hit | 10, 11 hit | 0, 7 hit | 1, 0 hit | 8, 0 hit |
| 1.4 constant | 1, 2 hit | 11, 2 hit | 17, 1 hit | 0, 0 hit | 1, 0 hit | 0, 0 hit |
| 2.0 constant | 5, 0 hit | 11, 0 hit | 27, 0 hit | 0, 0 hit | 3, 0 hit | 8, 0 hit |
| 2.0 dynamic (default) | 2, 0 hit | 11, 0 hit | 27, 0 hit | 0, 0 hit | 3, 0 hit | 8, 0 hit |

Totals of 152: Round 7 12 arrived, 19 hit; Round 8 42 and 12; Round 9 105 and 12.

## Limits

- Slow flight is not solved. At 1.2 m/s the second truck hits it on 11 of 30 random trips, and the 1.4 m/s mission
  fails 8 of 8, stuck near (45, 115) where that truck passes.
- It trained on this same map, so these numbers say little about another warehouse.
- Mission trips differ only by up to 0.4 m in start position, so eight of them are close to one flight.
- The simulator leaves out Unity rendering and ROS timing. Fly the live scene before using the model.

## Reproduce

The command is at the top of `ppo_avoidance_round9.yaml`; run `CourseVoxelDump.Run` in Unity first. The picked model is
`Training/results/ppo_traffic_round9.onnx` (gitignored), SHA-256
`148c29e0e3eba2c96ab3502f956b8ccfe766f0ac29ceb76a04ef01a572b92b0c`. Seeds 300, 301, 310 and 311 are now used.
