# Choosing the next drone obstacle avoidance algorithm

This report preserves the research before D* Lite implementation. For the later
implementation, route-reanchor repair, physical pass and observed three-algorithm
run times, see [verification](../verification.md). The research itself did not
benchmark candidates or establish a comparative performance advantage.

The useful shortlist is **D* Lite for incremental replanning, RRT-Connect for a
different planning family, and EGO-style trajectory optimization for future smooth
flight**. These serve different goals. None has demonstrated an improvement in
this project. Under the current axial movement contract, D* Lite is the closest
fit; for a comparison of substantially different algorithms, study RRT-Connect
first, with the adaptation caveats below.

## Question and scope

Which approaches beyond the existing A* and rule-based heuristic are worth
understanding, and which should be developed next? This report surveys the main
families and evaluates their fit, rather than selecting by popularity or published
speed alone. It assumes the supported warehouse workflow remains the starting
point. The user's research request authorizes no implementation or simulation.

Project facts come from [architecture](../architecture.md),
[verification](../verification.md), and inspection of `mapping/local_planner.py`,
`local_goals.py`, `occupancy.py`, and `control/motion_controller.py` under
`ROS1/package/python/drone_sorting/`:

- Unity supplies ideal local occupancy, including behind walls: 8 × 8 × 6 m,
  0.25 m cells, requested 10 Hz. This is not limited-visibility camera sensing.
- ROS retains observed static space for planning. Unknown space is blocked;
  fresh local evidence must separately authorize the loaded stopping sweep.
- The current A* mode uses a four-neighbor, fixed-height search with local-goal
  selection; the controller handles altitude alignment separately.
- Movement is axial with fixed heading and confirmed STOP before a turn/reversal.
  Loaded rectangular geometry, margin, expiry, reset and attachment checks apply.
- The current runs establish individual successes, not a controlled comparison.

Integration effort and recommendations below are engineering judgments from
these constraints. They are not measured performance rankings.

## Understand the layers before comparing names

A **path** describes where to travel. A **trajectory** also describes timing,
velocity and possibly acceleration. A **controller** makes the vehicle follow
that trajectory. A **safety filter** modifies or rejects unsafe proposals.

An obstacle avoidance system can combine these layers: a route search can find
the way around a wall, an optimizer can smooth that route, and a safety boundary
can reject the next movement when observations expire. Fast-Planner explicitly
combines kinodynamic search and B-spline optimization; EGO also combines search
with optimization. Thus, “A* versus MPC versus EGO” is not necessarily a comparison
of interchangeable modules. [Fast-Planner implementation](https://github.com/HKUST-Aerial-Robotics/Fast-Planner#fast-planner),
[EGO paper, Sections III–VI](https://arxiv.org/html/2008.08835v2)

## Main alternatives

### D* Lite: reuse earlier search when the map changes

**Idea:** maintain search information, repair affected costs when observations
change, and update the route as the robot moves. Its distinctive contribution is
incremental replanning. The original paper builds on Lifelong Planning A*; it is
closely related to your existing search family. [Koenig and Likhachev, 2002](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated3/koenig_dstarlite_aaai02b.pdf)

**Project fit:** strongest architectural fit. The grid, axial connections, loaded
clearance and shared command owner can remain. However, the current A* already
reuses valid route geometry, and local-goal selection performs its own reachability
search. Replacing only the inner search may leave much of the cost unchanged.
Changing local targets or resetting search frequently can also reduce reuse.

**Choose it for:** learning incremental graph search or addressing measured
replanning cost. Do not expect shorter routes merely because it is D* Lite, and
do not treat map repair as prediction of moving obstacles.

**Important adaptation:** the paper's navigation example assumes unknown cells
are traversable. That policy must not be copied here. Preserve observed-space
planning and fresh-sweep execution authorization. Its original performance
results do not establish a benefit on this project's small planning regions.

### RRT, RRT-Connect and RRT*: grow routes by sampling space

**Idea:** sample positions, grow a tree toward them, and reject connections that
collide. RRT-Connect grows two trees from the start and goal and attempts to join
them. It targets finding a feasible path. [Kuffner and LaValle, 2000](https://www.cs.cmu.edu/afs/cs/academic/class/15494-s16/readings/kuffner_icra2000.pdf)

RRT* adds cost-aware parent selection and rewiring. Its asymptotic optimality means
convergence toward an optimal solution with increasing samples under the paper's
assumptions; it is not an optimality guarantee within a short planning deadline.
Ordinary RRT does not have that optimality property. [Karaman and Frazzoli, 2011](https://arxiv.org/html/1105.1186v1)

**Project fit:** the clearest contrast to grid search and rule-based avoidance.
It becomes more attractive if the project later explores continuous 3D position
or more configuration variables. Today, transit is effectively a 2D grid problem,
so there is no demonstrated dimensionality advantage.

The main integration problem is the connector: standard straight connections can
be diagonal. A safe diagonal cannot simply be converted to X-then-Y travel: that
replacement can intersect an obstacle. An axial adaptation must construct and
check the actual multi-leg connector during tree growth and joining. That changes
the algorithm being evaluated; standard guarantees should not be asserted for
the adaptation without analysis. Rewiring costs would also need to reflect those
connections and, if optimizing execution time, turn/STOP overhead.

**Choose it for:** a distinct planning-family comparison. Start with bounded
RRT-Connect if feasible-route discovery is the question; add RRT* when improvement
of path cost over time is the question. Seeds, budgets and failures must be recorded.
The final destination may be outside observed space, so a documented local-goal
policy is still needed. Retaining the existing search-based local-goal selector
would make this a hybrid, not an entirely search-free mode.

### Artificial Potential Fields (APF): attraction and repulsion

**Idea:** combine attraction toward the goal with repulsion from nearby obstacles.
The resulting vector suggests a movement direction. These are virtual navigation
forces; implementing APF does not inherently require force-driven Unity flight.
[Khatib, 1986](https://journals.sagepub.com/doi/10.1177/027836498600500106)

**Limit:** basic potential fields can become trapped in local minima and exhibit
oscillation or trouble in narrow passages. Recovery or a higher-level route planner
is often needed; these limitations do not imply every modified potential-field
method has identical behavior. [Koren and Borenstein, 1991](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/borenstein_potential_field_limitations.pdf)

**Project fit:** a relatively small educational baseline, but limited new route
reasoning beyond the existing heuristic. Quantizing the vector to legal axial
actions changes its behavior, and swept loaded clearance remains necessary.
Choose it to study reactive failure modes, rather than expecting reliable escape
from warehouse dead ends.

### VFH+ / 3DVFH+: choose an open direction from a histogram

**Idea:** reduce nearby occupancy to directional obstacle bins, identify openings,
and score candidate directions using goal alignment and previous direction.
3DVFH+ extends the histogram to azimuth and elevation. Its paper reports Gazebo
quadrotor experiments; this alone is not physical-flight evidence.
[3DVFH+ paper, Sections 4–5](https://ceur-ws.org/Vol-1319/morse14_paper_08.pdf)

**Project fit:** a recognizable alternative to hand-written side-bypass rules,
especially if arbitrary directions or altitude choices become available. Restricting
it to four horizontal directions removes much of the histogram's benefit. Open
angular bins also cannot replace exact rectangular loaded-sweep checks.

PX4-Avoidance provides a historical drone implementation, but its repository was
archived on August 1, 2024 and explicitly says it is unmaintained. Study it as a
reference; importing that stack is not a maintenance shortcut. [PX4-Avoidance README](https://github.com/PX4/PX4-Avoidance)

### Dynamic Window Approach (DWA): evaluate reachable velocity commands

**Idea:** sample velocities reachable over a short interval, reject those without
safe stopping trajectories, and score the remainder for goal progress, clearance
and speed. The original method uses translational/rotational velocities for a
ground robot, not a quadrotor. [Fox, Burgard and Thrun, 1997](https://www.ri.cmu.edu/pub_files/pub1/fox_dieter_1997_1/fox_dieter_1997_1.pdf)

**Project fit:** useful if the next research question is local command selection
with prediction. A drone version needs a suitable motion model and command space.
With instantaneous kinematic stopping and mandatory axial turns, much of classical
DWA's dynamics reasoning is absent. A bounded library of legal axial rollouts
could fit, but should be called an adaptation and compared with the existing
heuristic. Short-horizon goal scoring alone does not establish a route out of a
large concave obstacle.

### EGO-Planner / Fast-Planner: optimize smooth flight trajectories

**Idea:** optimize a timed curve for smoothness, obstacle clearance and motion
limits. EGO avoids maintaining a complete Euclidean Signed Distance Field (ESDF),
instead obtaining obstacle information around colliding trajectory portions.
Its implementation uses A* to obtain collision-free guiding paths and checks a
fixed-radius tube around the final trajectory. It is consequently a new
optimization layer, not an A*-free replacement. [EGO paper, Sections III–VI](https://arxiv.org/html/2008.08835v2)

**Project fit:** a strong later direction if the goal becomes smooth multi-axis
flight. It requires a timed-trajectory execution contract and matching clearance
validation. Converting the curve into stop-at-each-turn axial legs loses the
property being investigated. The paper's tube model also needs reconsideration
for this project's asymmetric loaded assembly. Smooth kinematic execution could
be studied without restoring force flight, but would not verify real flight dynamics.

The original EGO repository recommends its EGO-Swarm successor even for one drone.
Both the original EGO and Fast-Planner repositories expose GPL-3.0 licenses;
their source and ROS packaging are references, not verified compatibility with
this project's transport/executor. [EGO repository](https://github.com/ZJU-FAST-Lab/ego-planner),
[Fast-Planner repository](https://github.com/HKUST-Aerial-Robotics/Fast-Planner)

### MPC / MPPI: predict and optimize the next control sequence

**Model Predictive Control (MPC)** repeatedly optimizes a finite future horizon,
applies its first action and replans. A quadrotor NMPC study incorporated predicted
moving obstacles, with laboratory experiments using Vicon to track the drone and
obstacles and a remote laptop for computation. Those conditions do not establish
performance from this project's occupancy alone. [Lindqvist et al., 2020, Sections II–III](https://arxiv.org/html/2008.00792v1)

**Model Predictive Path Integral control (MPPI)** samples and scores future control
sequences instead of relying on the same numerical optimization approach. A 2024
UAV study demonstrated onboard GPU computation and real-flight obstacle avoidance;
that implementation's hardware demand should not be generalized to every MPPI
variant. [Minařík et al., IROS 2024](https://arxiv.org/html/2407.09812v1)

**Project fit:** substantial future work. A kinematic predictive planner is possible,
but it would not demonstrate full quadrotor control. Continuous optimizers do not
naturally encode axial mode switches and STOP handshakes; discrete action-sequence
search would be a different formulation. Predicting moving obstacles additionally
requires motion estimation and map-memory changes. A collision penalty by itself
must not replace the existing hard execution checks.

## Other approaches worth recognizing

| Approach | What it adds | Why it is not the first recommendation here |
| --- | --- | --- |
| PRM / PRM* | A sampled roadmap reusable for route queries | Repeated queries on a stable known map are a different emphasis from the current rolling observation problem. A roadmap is not permission to use Unity's presentation map. |
| Velocity Obstacles / ORCA | Reject velocities leading to future agent collisions | Most relevant to moving agents. ORCA divides pairwise avoidance responsibility; uncooperative obstacles need different handling. |
| Control Barrier Functions (CBF) | Modify nominal control to satisfy safety conditions | A safety/control layer rather than a complete warehouse route planner. Guarantees depend on modeling and feasibility assumptions. |
| Learned policies, including imitation learning and reinforcement learning | Learn observation-to-action or observation-to-trajectory behavior | Introduces training, generalization and evaluation work beyond adding a classical planner. |

For the roadmap family, see [the sampling-based planning paper](https://arxiv.org/html/1105.1186v1).
For reciprocal assumptions and 2D/3D demonstrations, see [the ORCA authors' page](https://gamma-web.iacs.umd.edu/ORCA/).
A [quadrotor planning-plus-CBF study](https://iris.uniroma1.it/retrieve/6c0f6acd-3d2c-4d7d-ad0f-65334a759165/Cristofaro_preprint_Combining_2023.pdf)
also reports simulation collisions as obstacle speed/model approximations become
problematic; its abstract's guarantee must be read with those conditions.
[Learning High-Speed Flight in the Wild](https://arxiv.org/html/2110.05113v1)
demonstrates simulation-trained imitation learning transferred to real flight,
but reports failures as speed rises. It is evidence for a particular learned
system, not a general reliability guarantee or specifically reinforcement learning.

## Decision table for this project

Effort is relative integration effort, not a time estimate. “Current fit” includes
the command contract, not just whether an algorithm can read an occupancy grid.

| Candidate | Distinct contribution | Current fit | Main extra work | Select when… |
| --- | --- | --- | --- | --- |
| D* Lite | Incremental graph repair | High; medium effort | Persistent graph costs, changed-cell updates, local-goal interaction | Replanning efficiency is the question |
| RRT-Connect | Sampling-based route discovery | Medium; medium/high effort | Valid axial connectors, observed local goals, bounded sampling | Comparing different planning families is the question |
| RRT* | Improve sampled route cost over time | Medium/low; higher effort | Above plus rewiring and consistent cost definition | Anytime path-quality improvement is the question |
| APF | Vector-based reactive motion | Medium; lower initial effort | Axial action mapping, recovery, tuning | An educational reactive baseline is wanted |
| VFH+ / 3DVFH+ | Histogram-based opening selection | Medium/low; medium effort | Geometry-aware bins and legal action mapping | Directional local avoidance is the question |
| DWA adaptation | Short-horizon command scoring | Medium/low; medium/high effort | Appropriate dynamics/action model | Predictive local decisions are the question |
| EGO / Fast-Planner | Smooth timed trajectories | Low; high effort | Executor and trajectory-clearance architecture | Smooth flight becomes the goal |
| MPC / MPPI | Predictive planning/control | Low; high effort | Model, solver/rollouts, timing and failure handling | Dynamics or moving-obstacle prediction becomes the goal |

## Recommended next decision

1. **For a third, meaningfully different algorithm:** shortlist RRT-Connect first.
   It produces a useful comparison of grid search, reactive rules and sampling.
   Accept that an axial adaptation may not outperform A* and must be labelled
   accurately. RRT* is a subsequent option when optimizing route cost is central.
2. **For improvement with existing contracts:** shortlist D* Lite. Establish whether
   repeated search is a meaningful cost before expecting a practical gain. It is
   an incremental-search investigation, not a new avoidance paradigm.
3. **For a larger drone-navigation milestone:** study EGO-style optimization next.
   Explicitly authorize the movement-contract change before implementation.

I would not prioritize APF as the next production improvement, or start with
learned control, ORCA or NMPC for the present static, axial warehouse task.
They answer less immediate questions or introduce additional system changes.
This recommendation is conditional on the learning/development objective, not a
claim that one algorithm is best for drones in general.

## How a future comparison should answer the decision

This is a proposed protocol only; no tests or runs were started for this research.

Keep observation access, load geometry, safety approval, speed, start/goal and
execution rules fixed. State whether the local-goal policy is shared or part of
the candidate: otherwise improved goal selection can be mistaken for improved
route search. For axial adaptations, compare the actual executed paths.

Use an open route, a wall requiring initial motion away from the destination,
a U-shaped trap, a loaded narrow passage and an unreachable goal. Include stale
input and geometry-change holds. Sampling planners need multiple seeds and a
fixed planning budget; retain every failed attempt.

Measure physical success/contact/attachment/stop, distance, turn/STOP counts,
travel time and planning latency distributions. Separate time to first feasible
path from later cost improvement. Changed-map cases matter for D* Lite; static
straight corridors alone do not test its contribution. Dynamic-obstacle trials
would need separately agreed observation and prediction contracts.

## Evidence and limits

The inspected original papers and author repositories establish algorithm design
and author-reported evaluations. They do not establish loaded-package suitability
in this warehouse. An independent cross-family benchmark varies dimension and
narrow-passage geometry, illustrating why evaluation conditions matter; it does
not rank candidates for this project. [Luo and Hauser, IROS 2014 benchmark](https://motion.cs.illinois.edu/benchmark/)

No candidate was installed, compiled or benchmarked here. No comprehensive issue
audit or independent reproduction of the cited UAV experiments was performed.
Repository maintenance/license observations are a preliminary adoption screen,
not a dependency assessment. This is a focused family survey, not an exhaustive
catalog of every variant or the newest preprint.

Suggested reading order: RRT-Connect's algorithm description; D* Lite's motivation
and pseudocode; EGO's Sections III–VI. Use the 3DVFH+ and DWA papers to understand
the reactive alternatives, then MPC/MPPI if the goal expands toward prediction
and control.

Initially researched: 2026-12-13.
