# Teacher for the warehouse's timed traffic

**Decision (2026-12-26):** build the teacher and test it by itself. The transformer that copies it is a separate step.

## Why

Round 8 showed that PPO fails where it would have to wait or come back. A transformer can only learn that from
something that already does it, and none of the current planners does.

## What it is

An offline planner in `Training/ppo_avoidance/teacher.py`. It is allowed to cheat: it reads the whole map and every
truck's true future. It is not allowed to cheat on flying: it goes through the real `MotionController`, with the same
speed, 120 deg/s turn limit, 10 Hz decisions and safety box as PPO, plus one new action, **wait**. It is never meant
to fly live, and no ROS file changes.

## Approaches

| Option | For | Against |
|---|---|---|
| **Cost-to-go over place and time (picked)** | Gives the best action from any position, which correcting a drifting student needs | Needs a table per truck launch |
| One planned route, replayed | Simple | No answer once the drone is off the route |
| PPO with extra inputs as teacher | Reuses training | Same weakness it is meant to fix |

## How it decides

1. When a truck launches, its whole future is fixed. The teacher computes the time to the goal from every place at
   every moment of that future.
2. It searches whole 4-second manoeuvres (turns, straight flight, waiting), scores where each one ends with that
   table, and commits to the best for 1.5 s. It searches again when a truck launches or the drone drifts off the plan.
   Choosing one step at a time was tried first and dithered.
3. Trucks that have not launched count as parked: a stopped drone never launches them, so waiting for one is useless.
4. To launch a truck, the teacher lines up south of its lane and flies straight north, so the truck starts as early
   as possible, then gets clear. It does this for both trucks.

## Pass bar, set before the final test

Same trips as the Round 8 test: random seed 80 (60 per speed) and mission seed 81 (10 per speed), at 1.2, 1.4 and
2.0 m/s. Neither seed is used while building. Practice uses seeds 90 and up.

- no hits at all,
- at least 95% of random trips arrive at each speed,
- 10 of 10 missions arrive at each speed.

If it misses, that is reported and the bar stays.

## Result (2026-12-26): passed

`teacher.py` was frozen first (SHA-256 `6a038e5c...eba4dc`). Arrivals on the same trips, simulated offline:

| Speed | Random: Round 7 | Random: Round 8 | Random: teacher | Mission: Round 7 | Mission: Round 8 | Mission: teacher |
|---|---|---|---|---|---|---|
| 1.2 m/s | 7/60 | 22/60 | **60/60** | 0/10 | 1/10 | **10/10** |
| 1.4 m/s | 32/60 | 22/60 | **60/60** | 10/10 | 1/10 | **10/10** |
| 2.0 m/s | 29/60 | 28/60 | **60/60** | 2/10 | 3/10 | **10/10** |

- No hits in 210 trips. The controller's safety check stopped the drone once, on one 1.2 m/s random trip; it still
  arrived.
- Mission times average 106, 92 and 63 s. Round 7 takes 117 s at 1.4 m/s.
- The last practice round on the frozen file: 84 of 84 (seeds 111-113, including yard starts and shortened warnings).
- Round 7 was re-flown on the 1.2 and 1.4 m/s missions after the simulator edit and gave the same 0/10 and 10/10.

**Limits.** This is the offline simulator, not Unity. The teacher sees every truck's true future, so its score is a
ceiling for the transformer, not a forecast. It waits on only 0-2% of decisions: it mostly wins by launching trucks early
and steering clear, so the data will hold few examples of waiting. A student that sees only the drone's own view may
need to wait more than the teacher does. Check this when collecting data.

**Changed later the same day:** the teacher now also flies round truck 1's trigger area. The 210 of 210 above is the version before
that; the changed one arrived on 117 of 120 practice trips. See `2026-12-26-student-design.md`.
