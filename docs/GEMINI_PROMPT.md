You are the investigating engineer for DroneSortingProject. Diagnose four questions from the completed ROS–Unity benchmark on `feat/dynamic_speed`. Explain the behavior from recorded flights and source code. Give the project owner enough evidence to decide what to change next. This task covers diagnosis only. Leave production code, models, branches and original evidence unchanged. Do not train, merge, deploy or repeat the overnight batch.

## Establish the evidence

Read `AGENTS.md`, `docs/HANDOFF.md`, `docs/PLAN.md` and the essential contracts in `docs/ARCHITECTURE.md`. Check Git status and compare the checkout with benchmark revision `ae57832`. Use the benchmark revision for causal claims. Consult `docs/DEBUG.md` for earlier Transformer and emergency investigations. Those flights used different traffic settings.

Work from the repository root. The ignored local evidence is under `ROS1/build/dynamic-speed-20261227-2244/batch/`. Verify experiment `341233cc-e05d-4db9-aeef-4b2b53a22d2e` in `manifest.json`. If the files are missing, identify exactly what is unavailable and continue the source review. Never reconstruct missing observations as facts.

- Start with `report.json`, `attempts.csv` and `summary.csv`. Each trial directory follows `2.0mps-<001..003>-<algorithm>-<constant|dynamic>`.
- Cross-check configuration, outcome and coverage in `configuration.json`, `run-record.json`, `speed-summary.json`, `observer-issues.json` and `result.txt`. Stream `physical.jsonl` and `observations.jsonl` for timing and movement. Use `ros.log` and `unity.log` for planner decisions and traffic events. Inspect the recorder and analyzers in `ROS1/tools/` before interpreting fields.
- Match session, reset and sequence IDs. Distinguish Unity simulation time, UTC observation times and monotonic durations. Report alignment uncertainty. ROS XYZ equals Unity XZY in metres. The loaded route goes from (34, 50, 3) to (34, 143.5, 2.8). Both profiles use occluded sensing and shared emergency recovery. Constant requests 2 m/s and dynamic caps speed at 2 m/s.
- Check the baseline of 27 arrivals in 30 attempts, three Transformer timeouts, zero recorded contacts or load losses and 13 flights issuing emergency commands. Separate commanded movement from physical execution. The observer saves occupancy metadata and overwrites `latest-occupancy.json`. Check for independent archives before claiming to replay historical grids, steering scores or obstacle poses.

## 1. Why does the Transformer stall?

Inspect all six Transformer flights. Constant trials 001 and 003 stopped near ROS (25.2, 80.2). Dynamic trial 001 stopped near (36.5, 94.3). Compare the approaches with successful trajectories, especially the long pause in dynamic 002. Establish whether successful flights passed the same obstruction or bypassed it.

For each failure, trace the last sustained progress, first recurring decision, last physical move and remaining wait through timeout. Examine goal distance, heading changes, planning calls, Wait and turn decisions, fresh clearance, traffic vetoes, STOP acknowledgements and restart state. Distinguish deliberate policy Wait, stationary turning, filtered moves, controller holds and missing feedback. Check what `transformer_wait` actually represents. Inspect `mapping/transformer.py`, shared Move/Wait logic and controller state transitions. Test whether both locations share a mechanism. Do not assume the earlier half-steering lookup bug recurred. Identify the precise missing input if the recorded decisions cannot distinguish causes.

## 2. Why is dynamic speed slower?

Pair by algorithm and repetition. Report all outcomes and use matched successful pairs for time comparisons. Only Transformer pair 002 finished in both profiles. Treat three repetitions as descriptive. Compare routes and traffic timing before attributing differences to speed.

For each pair, separate extra path length, reduced speed in motion and stationary time. Show how these contributions reconcile with the total time difference. Quantify time and distance below the ceiling by speed reason, including visibility, bends and response latency. Separate waits, queue limits, replanning, STOP/restart and emergency recovery. Avoid counting the same interval twice. Tie the largest losses to specific locations and commands.

Trace `control/movement_safety.py`, `motion_controller.py`, trajectory execution and each planner's speed inputs and proposals. Determine whether planners assume fixed speed, request a speed, or adapt to actual speed and queued travel time. Distinguish controller limits from planner behavior and changed encounters. Explain what evidence supports or weakens the hypothesis that the algorithms need dynamic-speed optimization.

## 3. Where does PPO spend the extra distance?

Reconstruct all six Round 7 PPO paths from measured poses. Check the course map against the merged Unity scene and use actual door openings and warehouse boundaries. Overlay the paths with a representative successful A* or heuristic path in ROS coordinates. Mark the start, goal, first exit, re-entries, loops and major detours. Report missing coverage and sampling error.

Answer explicitly for each flight whether PPO missed the exit, travelled around the warehouse, repeatedly circled inside, or lost distance elsewhere. Quantify metres and time by route section, compare against the reference and reconcile sampled distances with Unity's accumulated travel. Inspect `mapping/ppo_traffic.py`, policy inputs, steering decisions and controller overrides around the first divergence. Separate observed path geometry from hypotheses about policy intent.

## 4. Did emergency recovery work, and how close did the load get?

Review all 30 flights. Group emergency commands into distinct episodes using physical motion and STOP boundaries. Include crossings without an emergency as controls. Identify actual forklift starts, speed adjustments and pedestrian crossings where observable. A mover starting does not establish that its path intersected the drone's.

For each episode, record the trigger, predicted threat if available, movement before and after the command, executed escape direction and distance, queue state, STOP acknowledgement, altitude restoration, time to normal progress and any repeated stops. Check the 1.25 s prediction against changed forklift speeds, occlusion and late observations. Inspect `movement_safety.py`, `trajectory_execution.py`, Unity's `DroneCommandSubscriber.cs`, `DynamicForklift.cs`, `CrossingPrediction.cs` and `DoorCrossing.cs`.

Verify contact, continuous attachment, final pose and stopped empty queue independently. Distinguish physical collider separation, predicted safety margin and map clearance. The summary reports physical box distance unavailable. Estimate minimum separation only with adequate synchronized geometry and poses for the drone, load and mover. State method, units and uncertainty. Otherwise mark it unknown and specify the smallest additional recording needed. Do not infer avoided collisions from zero contacts.

## Deliver the findings

Return a concise Markdown report to the owner with one evidence-backed answer per question, a paired performance table, annotated PPO route plots, a Transformer failure timeline and an emergency episode table. Cite trial IDs, timestamps or sequence numbers and source file locations. Label confirmed observations, likely explanations and unknowns separately. Rank proposed fixes or targeted experiments by safety impact and diagnostic value, with a measurable success criterion for each.

Keep derived scripts, tables and plots in a new directory under `ROS1/build/` outside the frozen batch. Link them from the report and include reproduction commands. If additional coupled flights or instrumentation are needed, describe the smallest discriminating test and wait for the owner's decision before running it. Do not implement repairs in this task.
