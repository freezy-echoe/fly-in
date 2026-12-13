*This project has been created as part of the 42 curriculum by your_login.*

# Fly-in

## Description

Fly-in routes a fleet of drones from a start zone to an end zone through
a network of connected zones, using as few simulation turns as possible.
Zones and connections have capacities, some zones are slow (restricted,
2 turns to enter), some are preferred (priority) and some cannot be
entered at all (blocked).

The program:

1. parses a map file and reports any error with its line number;
2. plans every drone with a cooperative space-time A* search;
3. replays the plan in an independent simulator that checks every rule;
4. proves a lower bound on the number of turns with a max-flow model,
   which shows when the plan is optimal;
5. prints the turns in the required format, with colored terminal
   visuals.

## Instructions

Requires Python 3.10 or later. The program itself has no dependency:
`requirements.txt` only lists the development tools.

```sh
make install                      # flake8, mypy, pytest
make run                          # hard/03 map with visuals
make run MAP=maps/easy/01_linear_path.txt ARGS=
python3 fly_in.py <map> [options]
```

| Option | Effect |
| --- | --- |
| *(none)* | one line per turn in the required format (colored in a terminal) |
| `-v`, `--visual` | draws the network after every turn, then the statistics |
| `-s`, `--stats` | prints the statistics after the turns |
| `--delay S` | waits `S` seconds between turns in visual mode (animation) |
| `--budget S` | time allowed for the extra randomised search (default 2 s) |
| `--color` / `--no-color` | force colors on or off (`NO_COLOR` is honoured) |

Other Makefile rules: `debug` (runs under `pdb`), `clean`, `lint`,
`lint-strict`, `test` (pytest, not graded) and `bench` (turn count of
every map).

## Results on the provided maps

| Map | Drones | Target | Turns | Lower bound |
| --- | ---: | ---: | ---: | --- |
| easy/01 linear path | 2 | ≤ 6 | **4** | 4, optimal |
| easy/02 simple fork | 4 | ≤ 8 | **4** | 4, optimal |
| easy/03 basic capacity | 4 | ≤ 6 | **4** | 4, optimal |
| medium/01 dead end trap | 5 | ≤ 12 | **8** | 8, optimal |
| medium/02 circular loop | 6 | ≤ 15 | **15** | optimal (see below) |
| medium/03 priority puzzle | 5 | ≤ 12 | **7** | optimal (see below) |
| hard/01 maze nightmare | 8 | ≤ 30 | **13** | 13, optimal |
| hard/02 capacity hell | 12 | ≤ 35 | **16** | 16, optimal |
| hard/03 ultimate challenge | 15 | ≤ 45 | **26** | 26, optimal |
| challenger/01 impossible dream | 25 | record 45 | **43** | 43, optimal |

Every map is solved in well under a second, apart from the challenger map
(2–3 s).

For the two medium maps the automatic bound is lower (10 and 7) because
the flow model is relaxed for restricted flights (see *Lower bound*).
Counting by hand gives the same answer as the planner:

* circular loop: every drone must fly over `loop_b-exit_point`
  (capacity 1). A flight holds the link for 2 turns, so at most one drone
  departs every 2 turns. The first departs on turn 3 and lands at the
  goal 2 turns later, so the sixth lands on turn 3 + 2·5 + 2 = 15.
* priority puzzle: the fast lane delivers one drone per turn from
  turn 4, and the slow lane one every 2 turns from turn 5. Five drones
  cannot all arrive by turn 6 (3 + 1 = 4 arrivals), so 7 is optimal.

## Rules as implemented

The subject leaves some details open. These are the choices made, all
enforced by `flyin/rules.py` and `flyin/simulation.py`:

* Turn `k` moves every drone from its position after turn `k-1` to its
  position after turn `k`. Capacities are checked on positions after
  each turn, so a drone leaving a zone frees its place for the same turn
  (drones can follow each other closely).
* Start and end zones have no capacity limit. A drone that reaches the
  end zone is delivered and is no longer tracked.
* Entering a restricted zone is a flight: on the first turn the drone is
  on the connection (printed `D<id>-<zone1>-<zone2>`, the connection
  name as written in the map), and on the next turn it must land. It
  cannot wait on the connection or turn back. While flying it is in no
  zone.
* `max_link_capacity` limits how many drones use a connection during one
  turn, both directions together. A flying drone counts on both turns of
  its flight, because it occupies the connection the whole time.
* Moving into a zone costs the zone's turns (restricted 2, others 1).
  Blocked zones and their connections are ignored. Priority zones cost 1
  turn and win ties between equally fast plans.
* A turn line lists only drones that moved. Waiting drones are omitted.

## Algorithm

### 1. Space-time A* with reservations (`flyin/planner.py`)

Drones are planned one after the other (*prioritised planning*). The
search state is `(zone, turn)`. From a state a drone can wait, move to a
normal or priority neighbour (`turn + 1`), or fly to a restricted
neighbour (`turn + 2`). A move is allowed only if the
**reservation table** (zone use per turn, connection use per turn,
filled by the drones already planned) still has room.

* The search minimises the **arrival turn**. The A* heuristic is the
  exact number of turns to the end ignoring other drones, computed once
  with a reverse Dijkstra (`DroneNetwork.turns_to_end`). It never
  overestimates, so each drone gets its earliest possible arrival.
* Ties between equally fast paths are broken by a cost tuple:
  1. *lazy* strategies prefer waiting at the start rather than mid-route,
     so drones do not block capacity-limited zones while waiting;
     *eager* strategies leave immediately;
  2. more priority zones entered;
  3. fewer moves, so a drone that has to wait does so instead of looping;
  4. optional random noise.
* The start zone is unlimited and every reservation ends at some turn,
  so a drone can always wait at the start until a path is free. The
  search therefore always succeeds when the end is reachable, and the
  method cannot deadlock. Its search limit is
  `last reserved turn + distance(start, end) + 2`.

Because each drone plans around those before it, the fleet spreads over
disjoint or overlapping paths on its own, waits strategically, and never
collides.

### 2. Strategy portfolio (`flyin/solver.py`)

Different maps favour different tie-breaks, so four deterministic
strategies run (lazy/eager × with/without priority preference). Each
plan is validated by the simulator, and the best one is kept (fewest
turns, then smallest total arrival time, then most priority zones). If
the best plan has not reached the lower bound, randomised tie-breaking is
tried until it does, until 50 attempts in a row bring nothing better, or
until the time budget runs out.

### 3. Lower bound by time-expanded max-flow (`flyin/bounds.py`)

To know how good a plan is, the network is copied once per turn:

* each zone becomes `in → out` with an edge whose capacity is the zone's
  `max_drones` (unlimited for start and end);
* `out(t) → in(t+1)` is waiting;
* each connection and turn gets a small gate node of capacity
  `max_link_capacity`, shared by both directions, leading to the
  neighbour at `t+1` (or `t+2` for a restricted zone);
* a source feeds `N` drones into `start(0)`, and every `end(t)` drains
  into a sink.

Any valid schedule finishing within `T` turns is a flow of `N` units in
this graph, so if the maximum flow (Dinic's algorithm, own
implementation) is below `N`, no schedule can finish in `T` turns. A
binary search finds the smallest feasible `T`. When the planner's result
equals this number, the plan is **proven optimal**: this is the case for
8 of the 10 official maps, including the challenger.

The flow model is a *relaxation*. A flow unit cannot remember that it is
in the middle of a flight, so the model counts a flight on its
connection only during the first turn. With a capacity-1 link into a
restricted zone the bound therefore allows one departure per turn
instead of one every two turns. The bound stays valid, but it is not
always tight.

### Complexity

Let `Z` be the zones, `C` the connections, `N` the drones and `T` the
number of turns.

* Parser: `O(lines)`.
* One A* search: at most `Z·T` states, each expanding its neighbours, so
  `O((Z + C)·T·log(Z·T))`. Planning the fleet: `N` searches. Paths are
  recalculated for each drone against the reservation table (no path
  cache, because each drone sees different reservations). The static
  distance table is computed once and reused.
* Memory: the reservation table holds at most one entry per
  (zone, turn) and (connection, turn), so `O((Z + C)·T)`.
* Lower bound: a graph of `O((Z + C)·T)` nodes, with Dinic run
  `log T` times. It is skipped on huge maps (`Z·T > 400 000`).
* 300 drones on `maps/custom/many_drones.txt` take under 3 s, most of it
  the optional randomised search (`--budget 0` turns it off).

## Visual representation

* **Colored turn lines**: every zone name in the output is painted in
  the map's `color` (24-bit ANSI). Unknown color names get a stable color
  derived from the name, and `rainbow` cycles colors. Colors are only
  emitted on a terminal, so piped output stays plain text in the exact
  required format.
* **Network view** (`--visual`): after every turn the zones are drawn at
  their coordinates (rank-compressed, so large coordinates still fit).
  Each cell shows the number of drones inside. `[n]` marks the start
  (drones still waiting) and the end (drones delivered), `R`/`P` mark
  empty restricted/priority zones and `x` blocked ones. Below the grid
  are the occupied zones with their drones and the drones in flight.
  With `--delay 0.3` it plays as an animation.
* **Summary**: turns, lower bound and whether the plan is optimal, the
  strategy used, drones moved per turn, average turns per drone, total
  weighted path cost and priority zones entered.

The grid shows bottlenecks forming and emptying, and makes it easy to
check by eye that no zone exceeds its capacity.

## Example

Input (`maps/custom/subject_example.txt`, the map from the subject):

```
nb_drones: 5
start_hub: hub 0 0 [color=green]
end_hub: goal 10 10 [color=yellow]
hub: roof1 3 4 [zone=restricted color=red]
hub: roof2 6 2 [zone=normal color=blue]
hub: corridorA 4 3 [zone=priority color=green max_drones=2]
hub: tunnelB 7 4 [zone=normal color=red]
hub: obstacleX 5 5 [zone=blocked color=gray]
connection: hub-roof1
connection: hub-corridorA
connection: roof1-roof2
connection: roof2-goal
connection: corridorA-tunnelB [max_link_capacity=2]
connection: tunnelB-goal
```

Output of `python3 fly_in.py maps/custom/subject_example.txt`:

```
D1-corridorA D3-hub-roof1
D1-tunnelB D2-corridorA D3-roof1
D1-goal D2-tunnelB D3-roof2 D4-corridorA
D2-goal D3-goal D4-tunnelB D5-corridorA
D4-goal D5-tunnelB
D5-goal
```

D3 takes the slow restricted route (`hub-roof1` is printed while it is in
flight) while the others queue through the priority corridor. Six turns
is optimal here: the corridor admits one drone per turn, and the slow
route only one every two turns.

## Project layout

```
fly_in.py            entry point
flyin/models.py      Zone, Connection, Position, DroneNetwork
flyin/parser.py      MapParser, ParseError (line-precise messages)
flyin/rules.py       MoveRules: legality of one drone's turn
flyin/simulation.py  Simulator: validates a schedule, builds the output
flyin/planner.py     ReservationTable, SpaceTimePlanner, Strategy
flyin/bounds.py      FlowGraph (Dinic), TurnLowerBound
flyin/solver.py      FlyInSolver: strategy portfolio and report
flyin/visualizer.py  Palette, TerminalVisualizer
flyin/cli.py         FlyInApp: command line
maps/                official maps, plus custom/ and invalid/ test maps
tests/               pytest suite (not graded)
```

## Resources

* D. Silver, *Cooperative Pathfinding*, AIIDE 2005: space-time A* with
  reservation tables.
* R. Stern et al., *Multi-Agent Pathfinding: Definitions, Variants, and
  Benchmarks*, SoCS 2019.
* L. R. Ford and D. R. Fulkerson, *Flows in Networks* (1962):
  time-expanded networks and flows over time.
* E. A. Dinic, *Algorithm for solution of a problem of maximum flow*,
  1970. Also the CP-Algorithms article on Dinic's algorithm.
* P. Hart, N. Nilsson, B. Raphael, *A Formal Basis for the Heuristic
  Determination of Minimum Cost Paths*, 1968 (A*).
* Python documentation: `heapq`, `dataclasses`, `enum`, `argparse`, and
  the mypy and flake8 documentation.

### Use of AI

An AI assistant was used to review the subject, discuss
algorithm options (prioritised planning vs. time-expanded flows), and
draft code, tests and this README. Every part was then read, run and
checked: rule edge cases against the simulator, turn counts against
the bounds and against hand calculations, and `make lint-strict`.
