# Transformer that copies the teacher

**Decision (2026-12-26):** train a transformer to copy the teacher, plus a version without history, then stop. Comparing
with Round 7 (step 3) and flying live (step 4) are separate steps.

## Why

The teacher passed the new traffic, but it reads the trucks' future, so it cannot fly the real mission. The student must
do it from what the drone itself senses. The version without history shows whether the transformer's memory is what
helps, or just the better teacher.

## Approaches

| Option | For | Against |
|---|---|---|
| **Copy, then correct in flight (picked)** | The teacher can label any position, so the student also learns to recover | Needs several rounds of flying and training |
| Copy recorded teacher flights only | Simplest | The student drifts into places the teacher never visited |
| Start PPO from the copy | Can go beyond the teacher | ML-Agents has no transformer policy; only worth it if copying falls short |

## What the student sees

Only what `traffic_v1` already receives live: the 12 x 12 m occupancy window with mover velocities, its own position,
heading and speed, and the goal. Five times a second it gets:

- the window at flying height as a 48 x 48 picture (occupied, too tight for the safety box, moving cells and velocity),
- Round 7's distances, predictions, nearest mover and trail,
- the goal's offset without Round 7's 20 m limit.

It does **not** get the map, the trucks' future, its last action, or its absolute position. Leaving out the last action
matters: "do the same again" is right most of the time, so a student that sees it learns to copy itself.

## What it does

The teacher's eight actions: five turns while flying, three while waiting, each held 0.2 s. The controller, its safety
checks, the 120 deg/s limit and the 1.2-2.0 m/s speeds are unchanged.

## The two versions

Same network, inputs, flights and training time. The transformer sees the last 12.8 s (64 steps); the other one sees
only the present step. Both keep Round 7's trail inputs, which are a small summary of the past, so "without history"
means without the transformer's memory.

## Training

1. The teacher flies, with short bursts of wrong actions so recoveries are recorded.
2. Both versions train on the GPU.
3. Each flies; the teacher labels what it would have done at every step. Both versions train on all flights together.
4. Repeat step 3 for up to five rounds, and stop early if more flights do not help.

Trips start in Warehouse A, at the mission start, or anywhere in the yard, at 1.2-2.0 m/s, with the scene's exact
traffic and with varied traffic. Everything is one course, so this does not show that it works in another yard.

## Seeds, fixed before training

| Use | Seeds |
|---|---|
| Training | 1000 and up |
| Choosing the round | 120 (random), 122 (mission) |
| Numbers reported for step 2 | 121 (random), 123 (mission) |
| Reserved for step 3, not flown now | 200 (random), 201 (mission) |

## Pass bar for step 3, fixed before training

Worth flying live if, on the reserved trips (60 random and 10 mission at each of 1.2, 1.4 and 2.0 m/s):

- at least 90% of random trips and 9 of 10 missions arrive at each speed,
- it is hit on fewer trips than Round 7.

## Result (2026-12-26): both versions trained

Training used 2,624 flights (975,200 steps): 624 by the teacher, 2,000 by the students with the teacher's corrections.

Choosing the round (seeds 120 and 122, 78 trips; arrived, hit):

| Round | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| Transformer | 68, 7 | 66, 3 | 73, 2 | **75, 0** | 74, 1 |
| Without history | 62, 6 | **66, 4** | 58, 9 | 61, 6 | 62, 5 |

By the rule, round 4 of the transformer and round 2 without history. Round 5 without history was flown first by
mistake (only rounds 3-5 had been compared). It did better than round 2 on the reported trips, so both are shown and the
stronger one is the comparison.

Arrivals on the reported trips (seeds 121 and 123, flown after the choice):

| Speed | Random: transformer | Random: no history, round 5 | Random: no history, round 2 | Mission: transformer | Mission: no history, round 5 | Mission: no history, round 2 |
|---|---|---|---|---|---|---|
| 1.2 m/s | 52/60 | 51/60 | 50/60 | 10/10 | 10/10 | 10/10 |
| 1.4 m/s | 57/60 | 57/60 | 52/60 | 10/10 | 10/10 | 10/10 |
| 2.0 m/s | 53/60 | 44/60 | 36/60 | 10/10 | 8/10 | 10/10 |
| All | **162/180**, 10 hits | 152/180, 10 hits | 138/180, 14 hits | **30/30** | 28/30 | 30/30 |

- **History helps, mainly at 2.0 m/s.** Trip by trip against round 5: 17 trips only the transformer finished, 5 only the
  other (exact paired test, p = 0.02). At 1.2 and 1.4 m/s there is no real difference, and hits are equal. Each version
  was trained once, so part of the gap may be luck of the training run.
- **1.2 m/s is under the step 3 bar** on these trips: 52/60 is 87%, the bar is 90%. A miss there is likely.
- **Seven of the ten hits** are truck 1 at 1.2 m/s, all in varied traffic, which can cut the truck's warning to 0.6 of
  the scene's 6 s. It set off when the drone was a median 3.4 m south of its lane, against 6.6 m on trips without a hit.
  The scene's own timing (all mission trips) gave no hits.
- The other failures are getting stuck, often near truck 1 or in front of truck 2's parking place.

Checks: the exported networks give the trained network's scores along a flight with waits and stops; the teacher file is
unchanged; Round 7 still scores 0/10 and 10/10 on its 1.2 and 1.4 m/s mission check.

**Limits.** Offline simulator only, and one course: training and test trips share the map.

Files: networks in `Training/results/student/` (`history_step.onnx` `31c40a87...`, `history_head.onnx` `74c4c92b...`;
`present_*` is round 5, `r2_present_*` round 2). That folder is not in git, so back it up before cleaning.

## Step 3 (2026-12-26): far better than Round 7, but the pass bar is missed

The frozen transformer and Round 7 flew the same reserved trips (seeds 200 and 201), offline, once each.

| Speed | Random: Round 7 | Random: transformer | Bar | Mission: Round 7 | Mission: transformer | Bar |
|---|---|---|---|---|---|---|
| 1.2 m/s | 5/60 | 45/60 (75%) | **missed** | 0/10 | 10/10 | met |
| 1.4 m/s | 21/60 | 55/60 (92%) | met | 9/10 | 10/10 | met |
| 2.0 m/s | 20/60 | 52/60 (87%) | **missed** | 1/10 | 9/10 | met |

- Hits over all 210 trips: transformer 13, Round 7 41 (bar met).
- Arrivals over all 210 trips: transformer 181, Round 7 56. 132 trips only the transformer finished, 7 only Round 7.
- The bar needs 90% of random trips at every speed, so **the transformer does not pass**. The bar stays.
- **1.2 m/s: truck 1 with little warning.** It caused 10 of the 11 hits there. With 3.6-4.8 s of warning 10/22 trips
  arrived (9 hits by truck 1); with 4.8 s or more, 35/38 (1 hit). The scene gives 6 s. Round 7 was not hit by truck 1
  on any of these trips, so this weakness is the transformer's own.
- **2.0 m/s: getting stuck, never hit.** All 8 random failures are "stuck", 6 of them in front of truck 2's parking
  place at about (44-49, 124).

Seeds 200 and 201 are now used. After any further training, use new ones.

## Step 4 (2026-12-26): live in ROS and Unity, 9 of 9 missions

Flown although step 3's bar was missed, at the user's request. ROS Noetic in Docker, Unity in batch mode, the saved scene
with its own traffic, default start and goal (34, 143.5, 2.8). Three flights per speed, planned beforehand; every attempt
counts.

| Speed | Arrived | Contact | Time, first move to goal | Distance | Offline, same start |
|---|---|---|---|---|---|
| 1.2 m/s | 3/3 | 0 | 105.0, 105.0, 105.5 s | 126.1-126.4 m | 105.1 s, 126.0 m |
| 1.4 m/s | 3/3 | 0 | 90.8, 90.9, **116.6** s | 127.3, 127.4, **160.9** m | 91.1 s, 127.1 m |
| 2.0 m/s | 3/3 | 0 | 63.3, 63.7, 65.0 s | 126.2-127.5 m | 64.5 s, 128.3 m |

- `verify_warehouse.py`'s checks passed on all nine: at the goal, stopped, package attached. The tool falls back to an old
  goal when a trace records none, so it was given the current goal.
- Both trucks set off on every flight (`FORKLIFT_START` in `unity.log`). Unity logs nothing for the flagman, so whether he
  walked was not checked.
- **One flight nearly missed.** The third at 1.4 m/s passed truck 2 on the east without launching it, reached (50, 125),
  turned back, launched it at 84 s instead of about 60 s, and then arrived. Offline, getting stuck there is the main
  failure at 2.0 m/s.
- The live planner takes about 1.2 ms a call (9.3 ms at most) and decides every 0.116 s, not 0.10 s, because it is paced
  by Unity's frames.

Nine flights from one start show that the mission works live. They do not change step 3's result for other starts or for
traffic with less warning.

**In ROS.** `drone_sorting/mapping/ppo_history.py` holds the planner; `Training/ppo_avoidance/student.py` now imports it, so
training and live flights share one implementation (48 of 48 re-flown step 3 trips were identical). It is opt-in:

    roslaunch drone_sorting warehouse.launch algorithm:=ppo ppo_contract:=history_v1 speed:=1.4

The controller supplies the snapshot's age, since Unity's simulation clock is not the ROS clock, and a new destination
clears the memory. It accepts 1.2-2.0 m/s only. In the ROS image all six new tests pass; the full suite has the same 4
failures with and without these changes (clean images of this branch and of `feat/milestone2`, two runs each). Traces: `ROS1/build/milestone2/history_*` (not in git).
