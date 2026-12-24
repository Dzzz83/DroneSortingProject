# A* and D* Lite, with a simple example

Both algorithms find a route through a map. The main difference is what they
reuse when a new route is needed:

- **A*** starts a fresh search using the current map and drone position.
- **D* Lite** keeps earlier search calculations and repairs them when connections
  change or the drone moves.

Starting a fresh search does not mean forgetting the map. A* can still use all
previously observed obstacles and free space.

## Example: a blocked connection

Imagine this small map. Letters are locations, lines are connections, and numbers
are travel costs. `S` is the drone's starting location; `G` is the goal.
Connections can be travelled in either direction.

```text
S ──1── A ──1── B ──1── C ──1── G
 \      /
  1    2
   \  /
    X
```

The best route is `S → A → B → C → G`, costing `1 + 1 + 1 + 1 = 4`.

D* Lite calculates backward from the goal and retains information like this:

| Location | Calculated remaining cost to G |
| --- | ---: |
| G | 0 |
| C | 1 |
| B | 2 |
| A | 3 |
| S | 4 |

Now the connection between `S` and `A` becomes blocked:

```text
S ──×── A ──1── B ──1── C ──1── G
 \      /
  1    2
   \  /
    X
```

### What A* does

A* starts a new search from `S`. It discovers the following costs from `S`:

```text
Reach X: 1
Reach A through X: 1 + 2 = 3
Reach B: 3 + 1 = 4
Reach C: 4 + 1 = 5
Reach G: 5 + 1 = 6
```

It searches through the unchanged `A → B → C → G` section again. Its heuristic
guides the search, but ordinary A* does not retain the previous search's cost
records for replanning.

### What D* Lite does

D* Lite invalidates the old cost at `S`, because the direct connection to `A`
is blocked. However, its stored cost of **3 from A to G remains valid**: the
blockage did not change `A → B → C → G`.

The repair establishes:

```text
X → G: 2 to reach A + A's stored cost of 3 = 5
S → G: 1 to reach X + X's cost of 5        = 6
```

It can reuse the costs at `A`, `B`, `C` and `G` instead of recalculating them.
Both algorithms return the same route: `S → X → A → B → C → G`, costing **6**.

Imagine thousands of locations between `A` and `G`. Reusing their valid costs can
save much more work than in this tiny example.

This is a simplified explanation of cost reuse, not an exact queue-processing
trace. D* Lite keeps stored costs and costs derived from neighboring locations;
disagreements enter a priority queue for repair. Changes can propagate through
many dependent locations. A large blockage can therefore require a large repair,
and D* Lite is not always faster.

## Route reuse versus search reuse in this project

A **route** is a sequence of locations to follow. **Search state** includes the
cost records used to find routes, including information beyond the chosen route.

| Situation | A* mode | D* Lite mode |
| --- | --- | --- |
| Existing route is still valid | Can keep following it | Can keep following it |
| A new search is needed | Starts a fresh search | Can repair retained search state |
| Useful earlier search costs | Not retained between searches | Retained when applicable |

Our A* mode already reuses a valid route. That controller policy does not change
the A* search algorithm. D* Lite adds reuse of the underlying search calculations.
In this project, changes such as a new local goal or vehicle geometry reset
D* Lite's search state; it does not retain everything indefinitely.

Both modes use the same loaded-clearance and movement safeguards. Retained
search information never replaces fresh clearance approval. Recorded runs have
not established a reliable performance advantage for D* Lite here.

## Nearby goals in this project

The final destination can be roughly 70 m away, while Unity observes an
8 × 8 × 6 m window around the drone. ROS remembers observed space, but initially
does not know a complete route to the destination. The local-goal selector chooses
a reachable nearby goal, normally within 4 m; A* or D* Lite then finds a route to
it. As the drone progresses, another local goal leads it toward the destination.

For example: `drone → nearby point around boxes → next nearby point → Delivery B`.
These points are selected by ROS, not predefined Unity waypoints. Fresh clearance
still authorizes every movement. In the current implementation, choosing a new
local goal resets D* Lite's search state, so reuse is limited across those goals.
This is an implementation choice, not a universal restriction of D* Lite.

See [architecture](data-contracts.md#incremental-grid-replanning) for implementation
details and [verification](verification.md) for measured results and limitations.
