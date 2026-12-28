# Transformer that copies the teacher

> **Current usage.** Use [the README launch command](../../../README.md#run)
> with `algorithm:=transformer`. The [planner](../../../ROS1/package/python/drone_sorting/mapping/transformer.py)
> and [tests](../../../ROS1/tests/test_transformer.py) were renamed after these
> experiments. The recorded flights predate the split from PPO.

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

**In ROS.** At the time of the study, ROS and the offline student shared
`drone_sorting/mapping/ppo_history.py` through `Training/ppo_avoidance/student.py`.
All 48 re-flown step 3 trips were identical. The original opt-in selector
`ppo_contract:=history_v1` has since been retired.

The controller supplies the snapshot's age, since Unity's simulation clock is not the ROS clock, and a new destination
clears the memory. It accepts 1.2-2.0 m/s only. In the ROS image all six new tests pass; the full suite has the same
failures with and without these changes. Traces: `ROS1/build/milestone2/history_*` (not in git).

## Training the weak spots (planned 2026-12-26, before any new training)

**What a diagnosis on 108 practice trips (seed 124) showed.** The teacher took over the student's failed trips at chosen
moments.

- Hits by truck 1: the teacher saved 11 of 16 when it took over as the truck set off, but only 1 of 16 once the drone
  could see it moving. Reacting is too late. The mistake is being in the lane at all.
- Stuck trips: the teacher saved nearly all of them, even 20 s before the end. More corrected flights should help.

**What changes in the teacher** (`teacher.py`; the version tested in step 1 is kept as `Training/results/teacher_v1.py`):

1. A truck that does not seal the way is best never launched, so its trigger area is flown round. That is truck 1: there is
   room to its west, for about 8% more time. Truck 2 seals Warehouse B, so it is still launched on purpose.
2. Before a truck sets off, the teacher plans with its usual and earliest warning, not its true one, because the drone
   cannot know that. Otherwise the student is shown decisions it cannot explain.

**Consequence to know about:** if this works, truck 1 usually stays parked. The drone avoids it by route, not by dodging.

**Training.** The transformer continues from its current weights, on new flights by the changed teacher and by the student
with corrections, with extra starts near truck 2. Labels from earlier rounds are kept only where the change makes no
difference: inside Warehouse A, and past truck 1 once truck 2 has set off.

**Seeds.** Training 1010000 and up. Choosing the round: 125 (random, 60 per speed) and 122 (mission). Final test, flown
once by the chosen round and by Round 7: **202 (random, 60 per speed) and 203 (mission, 10 per speed)**. The pass bar is
the one from step 3, unchanged.

**Progress on practice trips (random seed 125, 60 per speed; mission seed 122, 6 per speed).** Before: 49, 54, 53.

| Round | 1.2 m/s | 1.4 m/s | 2.0 m/s | Mission | Hits (random) |
|---|---|---|---|---|---|
| 10 (teacher's flights only) | 21 | 21 | 55 | 6 of 18 | 40 |
| 11 | 53 | 57 | 55 | 18 of 18 | 4 |
| 12 | 49 | 55 | 53 | 18 of 18 | 2 |
| 13 | 57 | 58 | 52 | 17 of 18 | 3 |

Truck 1 caused one hit in rounds 11 to 13 together. What remains is mostly the door beside truck 2. Rounds 14 and 15 were added
after seeing this table, with 8000 training steps instead of 4000. Seeds 202 and 203 had not been flown.

Rounds 14 and 15 did not help at 2.0 m/s (51 and 50 of 60) and the held-out loss rose from 1.17 to 1.41, a sign of overfitting.

**Hovering, a planner fault.** Tracing the trips stuck in Warehouse A in rounds 14 and 15 showed the drone standing still for
the whole minute. It either turned left and right by turns (90, 114, 90 degrees...) or asked for the same blocked move up to
hundreds of times. The teacher's corrections flip too when it is asked from that spot, so training cannot remove this.
`HistoryPlanner.futile` now passes over blocked moves, and turns back the way it just turned, once the drone has been in one
place for a second. Plain waiting and clear moves are never overruled. Both cases have tests in `test_ppo_history.py`.

**Choice, written before any candidate had been read:** old model, rounds 11, 13, 15, and the averaged weights of rounds
11-15 and 13-15, all with the hover rule, on practice seeds 125 and 126 (random, 60 per speed each) and 122 (mission, 6 per
speed). Most arrivals wins, then fewest hits. The final test on seeds 202 and 203 is flown once, by the winner and Round 7.

### Result (2026-12-26): the bar is met at every speed

Practice trips, all with the hover rule (378 trips each):

| Model | Arrived | Hit | Random at 2.0 m/s |
|---|---|---|---|
| **Average of rounds 13-15 (chosen)** | **367** | 3 | 114 of 120 |
| Average of rounds 11-15 | 365 | 2 | 111 |
| Round 13 | 363 | 6 | 109 |
| Round 15 | 360 | 6 | 107 |
| Round 11 | 354 | 16 | 115 |
| Old model | 343 | 31 | 115 |

So the hover rule did most of the work at 2.0 m/s, and the training did most of it at truck 1.

Final test, seeds 202 and 203, flown once. "Before" is the step 4 model without the rule, flown for reference:

| Speed | Random: Round 7 | Random: before | Random: now | Needed | Mission: Round 7 | Mission: before | Mission: now | Needed |
|---|---|---|---|---|---|---|---|---|
| 1.2 m/s | 8/60 | 51/60 | **59/60** | 54 | 0/10 | 10/10 | **10/10** | 9 |
| 1.4 m/s | 20/60 | 53/60 | **59/60** | 54 | 10/10 | 10/10 | **10/10** | 9 |
| 2.0 m/s | 23/60 | 55/60 | **57/60** | 54 | 0/10 | 10/10 | **10/10** | 9 |

All 210 trips: 205 arrived (before 189, Round 7 61) and 3 hits (before 13, Round 7 38). Truck 1 hit nobody (before: 9). All
three remaining hits are by truck 2 at 2.0 m/s; two more trips got stuck. Truck 1 sets off on 6 of 30 mission trips (before:
30 of 30), and on 114 of 180 random trips. Truck 2 sets off on every trip.

The final study runs used the new model and hover rule. The live flights of step 4 were flown with
the previous model and without the rule; this version's own live flights are at the end. The previous model is
`Training/results/student/history_*.onnx`. The changed teacher is not re-tested on reserved trips; on practice it arrived on
117 of 120.

## Live flights of this version (planned 2026-12-26, before flying)

Same setup as step 4: ROS image rebuilt with the averaged model and the hover rule, Unity in batch mode, the saved scene and
its own traffic, default start and goal. Three flights each at 1.2, 1.4 and 2.0 m/s in turns; every attempt counts and none is
repeated because of its outcome. Traces go to `ROS1/build/milestone2/final_*`.

### Result (2026-12-26): 9 of 9, no contact

| Speed | Arrived | Contact | Time, first move to goal | Distance | Step 4 (previous model) | Offline, same start |
|---|---|---|---|---|---|---|
| 1.2 m/s | 3/3 | 0 | 101.1, 104.0, 104.5 s | 121.1-124.9 m | 105.0-105.5 s | 101.1 s, 121.1 m |
| 1.4 m/s | 3/3 | 0 | 89.9, 90.8, 89.9 s | 123.7-126.9 m | 90.8, 90.9, 116.6 s | 87.1 s, 121.7 m |
| 2.0 m/s | 3/3 | 0 | 62.7, 62.9, 63.1 s | 122.4-123.7 m | 63.3-65.0 s | 64.5 s, 125.6 m |

- `verify_warehouse.py`'s checks passed on all nine. No flight missed truck 2's trigger and had to turn back, as one did in step 4.
- **Truck 1 still set off on 5 of 9** (2 at 1.2 m/s, 3 at 1.4 m/s, 0 at 2.0 m/s); offline it stays parked from this start. It
  went off as the drone passed the edge of its trigger area at x = 47, with 4.0-5.9 s of warning.
- **Distances**, from replaying each recorded path through the simulator's traffic (its launch times agree with
  `FORKLIFT_START` in `unity.log` to 0.1 s on all 18 live flights): truck 1 never came within 2.3 m. The nearest the drone came
  to truck 2 was 0.70-0.78 m, passing it once it had stopped. That is the same as in step 4.
- The flagman set off in every replay, at 50 s or later. Unity still does not log him.
- After the flights `ppo_history.py` got type annotations for CI's Pyright check, and `action` starts at 0 instead of None (it is
  always chosen before use). Re-flown offline trips are identical to the final test's.
- ROS suite in the image, repository mounted: two `HeuristicControllerTests` fail in 3 of 3 runs, with and without these changes.
