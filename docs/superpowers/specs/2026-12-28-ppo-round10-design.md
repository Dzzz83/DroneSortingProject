# PPO Round 10: slow flight and the second truck

**Result:** offline, Round 10 keeps Round 9's arrivals at 2.0 m/s and fixes most of its failures at 1.2 and 1.4 m/s.
It has not flown live and is not installed. Network, 61 inputs and ROS code are unchanged (`traffic_v1`).

## What was wrong

In all 12 slow-flight hits traced, the drone had just entered the second truck's lane (near X 41-47, Y 116-118) when the
truck turned into it. The drone then flew east along the lane at 1.2-1.4 m/s, ahead of a truck doing 2.1-2.9 m/s, instead
of stepping back out of the lane. On the 1.4 m/s mission it stopped inside the parked truck's margin and never moved.

These trips can be flown: on 28 random slow trips A* arrived 22 times and the installed transformer 16.

## What changed in training

- Being in a moving truck's path costs reward from 4 s ahead, more as it nears; a hit costs 8 instead of 4.
- Half the trips fly at 1.1-1.5 m/s.
- Drill arenas (`PPO_DRILL_ARENAS`) practise only the meeting with the second truck, 20-40 s instead of a whole trip.

The penalties alone did not lower the hit rate; the drills did, from about 30% to 4% of drills. They also made the drone
forget the start of the trip, so a last stage used fewer drills and more trips from Warehouse A. Stages and commands are
at the top of `ppo_avoidance_round10.yaml`. Round 9 was trained with the code of `141f441`.

2.0M of the last stage was picked on seeds 320 and 321: 65 of 78 arrived, 3 hits; 1.5M and 3.0M also arrived 65 times.

## Final test

Seeds 330 and 331, flown once, not used for any choice. Arrived, then hit:

| Speed | R9 random (30) | R10 random (30) | R9 mission (8) | R10 mission (8) |
|---|---|---|---|---|
| 1.2 constant | 9, 6 hit | 28, 1 hit | 8, 0 hit | 8, 0 hit |
| 1.4 constant | 15, 2 hit | 27, 0 hit | 0, 0 hit | 8, 0 hit |
| 2.0 constant | 26, 0 hit | 26, 0 hit | 8, 0 hit | 7, 0 hit |
| 2.0 dynamic (default) | 26, 0 hit | 26, 0 hit | 8, 0 hit | 8, 0 hit |

Smallest gap to the second truck while it moves (`clearance.py`, first 14 random and 3 mission trips of those seeds):

| Speed | R9 median, least | R10 median, least | R9 under 1 m | R10 under 1 m |
|---|---|---|---|---|
| 1.2 random | 0.62, 0.00 m | 2.02, 0.80 m | 8 of 11 | 1 of 14 |
| 1.4 random | 1.35, 0.85 m | 1.81, 0.34 m | 3 of 10 | 2 of 13 |
| 2.0 dynamic random | 1.37, 0.73 m | 2.20, 1.10 m | 2 of 12 | 0 of 12 |
| 2.0 dynamic mission | 1.87, 1.83 m | 2.11, 1.27 m | 0 of 3 | 0 of 3 |

## Limits

- The supervisor's stops beside the truck are not shown to be fixed. Live, Round 9 had one on 5 of 5 missions at
  0.7-1.1 m; the simulator gave it none on 3 missions, at 1.8 m. On random trips at 2.0 m/s both rounds had 3 in 12.
- It is more careful and so slower: where both arrived, the 2.0 m/s dynamic mission took 93 s against 84 s, random
  trips 91 s against 85 s, and the 1.2 m/s mission 164 s against 122 s. Some random trips wander up to 478 m.
- One 2.0 m/s constant mission of eight stalled near (35, 90), which Round 9 did not do.
- It trained on this same map, and the drills on this truck, so it says little about other warehouses.

The model is `Training/results/ppo_traffic_round10.onnx` (gitignored), SHA-256
`3e67fc5f6c47cdbb1bf55d935729ccdb6ff9b2e25c179772261d79a720645b31`. Seeds 320, 321, 330 and 331 are now used.
