# Four-planner benchmark

Complete. No further run is scheduled. The 40 coupled ROS–Unity trials used
the [tracked course](HANDOFF.md), an attached load, 48-cell occluded sensing
and dynamic speed capped at 2 m/s. PPO used frozen Round 7 with
`ppo_approach_wait:=false`.

| Planner | Successes | Mean distance | Mean flight time |
| --- | ---: | ---: | ---: |
| A* | 9/10 | 110.7 m | 72.3 s |
| D* Lite | 9/10 | 110.5 m | 67.3 s |
| Heuristic | 9/10 | 165.0 m | 107.3 s |
| PPO | 10/10 | 127.7 m | 64.6 s |

Means include only flights that passed both physical and motion checks.
Flight time excludes the final verification dwell. All three rejected
flights passed physical arrival. See [motion failures](DEBUG.md#benchmark-motion-failures).

## Local evidence

Under `ROS1/build/customer-dynamic-01/`, use `report/work/audit.json` for
the scored attempts and `report/work/verified.json` for the slide values.
The main `batch/` alone gives incorrect counts. The audit uses
`dstar-replacement/` for D* Lite 1 (two Unity sessions) and
`heuristic-replacement/` for heuristic 10 (shutdown). Keep the interrupted
pre-fix batch under `ROS1/build/yard-split-20261228/` separate.
