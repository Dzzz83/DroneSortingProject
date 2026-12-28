# PPO Round 10: slow flight and the second truck

**Result:** offline, Round 10 fixes most of Round 9's failures at 1.2 and 1.4 m/s and arrives about as often at 2.0 m/s.
It keeps farther from the second truck while that truck moves, but not once it has parked, and the supervisor still steps
in on most 2.0 m/s missions. It has not flown live and is not installed. Network, 61 inputs and ROS code are unchanged.

## What was wrong

In all 8 of Round 9's slow-flight hits in the final test (and 12 more from the first Round 10 stage), the drone had
entered the second truck's lane (near X 43-47, Y 116-119) when the truck turned into it. The drone then flew east along
the lane at 1.2-1.4 m/s, ahead of a truck doing 2.0-2.8 m/s, instead of stepping back out of the lane. On the 1.4 m/s
mission it stopped inside the parked truck's margin and never moved.

These trips can be flown: on 28 random slow trips A* arrived 22 times and the installed transformer 16.

## What changed in training

- Being in a moving truck's path costs reward from 4 s ahead, more as it nears; a hit costs 8 instead of 4.
- Half the trips fly at 1.1-1.5 m/s.
- Drill arenas (`PPO_DRILL_ARENAS`) practise only the meeting with the second truck, 20-40 s instead of a whole trip.

The penalties alone did not lower the hit rate; the drills did, from about 30% to 4% of drills. They also made the drone
forget the start of the trip, so a last stage used fewer drills and more trips from Warehouse A. Stages and commands are
at the top of `ppo_avoidance_round10.yaml`. Round 9 was trained with the code of `141f441`.
The training code and settings changed between stages and only the last state is committed, so the earlier stages
cannot be repeated exactly.

2.0M of the last stage was picked on seeds 320 and 321: 65 of 78 arrived, 3 hits; 1.5M and 3.0M also arrived 65 times.

## Final test

Seeds 330 and 331, flown once, not used for any choice. Arrived, then hit:

| Speed | R9 random (30) | R10 random (30) | R9 mission (8) | R10 mission (8) |
|---|---|---|---|---|
| 1.2 constant | 9, 6 hit | 28, 1 hit | 8, 0 hit | 8, 0 hit |
| 1.4 constant | 15, 2 hit | 27, 0 hit | 0, 0 hit | 8, 0 hit |
| 2.0 constant | 26, 0 hit | 26, 0 hit | 8, 0 hit | 7, 0 hit |
| 2.0 dynamic (default) | 26, 0 hit | 26, 0 hit | 8, 0 hit | 8, 0 hit |

Smallest gap to the second truck (`clearance.py`, first 14 random trips; 8 missions at 2.0 m/s, 3 at slow speeds),
measured after the checkpoint was chosen. "Stepped in" is trips where the supervisor acted anywhere in the flight, out of
those that met the truck. Each cell is Round 9, then Round 10:

| Trips | Median gap, truck moving | Median gap, whole flight | Least gap, whole flight | Stepped in |
|---|---|---|---|---|
| 1.2 random | 0.62, 2.02 m | 0.62, 0.55 m | 0.00, 0.49 m | 10 of 11, 5 of 14 |
| 1.2 mission | 3.19, 2.31 m | 1.56, 0.58 m | 1.53, 0.58 m | 0 of 3, 1 of 3 |
| 1.4 random | 1.35, 1.81 m | 1.07, 0.56 m | 0.85, 0.34 m | 6 of 10, 5 of 13 |
| 1.4 mission | 0.10, 2.18 m | 0.10, 0.56 m | 0.08, 0.53 m | 3 of 3, 0 of 3 |
| 2.0 constant random | 1.46, 1.77 m | 1.37, 0.57 m | 0.69, 0.50 m | 9 of 12, 5 of 11 |
| 2.0 constant mission | 1.85, 1.21 m | 0.65, 0.55 m | 0.51, 0.50 m | 8 of 8, 7 of 7 |
| 2.0 dynamic random | 1.37, 2.20 m | 1.37, 1.07 m | 0.69, 0.54 m | 9 of 12, 8 of 12 |
| 2.0 dynamic mission | 1.86, 2.15 m | 1.02, 0.90 m | 0.62, 0.56 m | 8 of 8, 6 of 8 |

For Round 9 this agrees with its live flights: 0.7-1.1 m, just after the truck parked, with a supervisor stop each time.

## Limits

- Clearance is only half fixed. Round 10 waits for the truck and then passes the parked truck closely, about 0.5-1 m.
  The threat penalty stops when the truck does, so nothing in training discouraged that.
- It is more careful and so slower: where both arrived, the 2.0 m/s dynamic mission took 93 s against 84 s, random
  trips 91 s against 85 s, the 1.2 m/s mission 164 s against 122 s, and 1.4 m/s random trips 146 s against 122 s. Some random trips wander up to 478 m.
- The eight mission starts are nearly the same, so they count as roughly one flight.
- One 2.0 m/s constant mission of eight stalled near (35, 90), which Round 9 did not do.
- It trained on this same map, and the drills on this truck, so it says little about other warehouses.

The model is `Training/results/ppo_traffic_round10.onnx` (gitignored), SHA-256
`3e67fc5f6c47cdbb1bf55d935729ccdb6ff9b2e25c179772261d79a720645b31`. Seeds 320, 321, 330 and 331 are now used.
