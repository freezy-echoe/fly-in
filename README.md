*This project has been created as part of the 42 curriculum by your_login.*

# Fly-in

## Description

Fly-in moves a group of drones from a start zone to an end zone, through
a map of connected zones, in as few turns as possible.

The map has a few rules. Each zone can only hold so many drones at once,
and each connection can only carry so many drones per turn. Restricted
zones take 2 turns to enter, priority zones are preferred, and blocked
zones can't be entered at all.

The program reads a map file, plans a route for every drone, checks that
the plan breaks no rule, and prints it turn by turn.

## Instructions

You need Python 3.10 or newer.

```sh
make install     # installs flake8, mypy and pytest
make run         # runs a hard map with the visual mode
python3 fly_in.py maps/easy/01_linear_path.txt
python3 fly_in.py maps/hard/02_capacity_hell.txt --visual --stats
```

Options:

- `--visual` draws the map after every turn
- `--stats` prints the number of turns and some numbers about the run
- `--delay 0.3` slows the visual mode down so it plays like an animation
- `--no-color` turns the colors off

Other Makefile rules: `debug`, `clean`, `lint`, `lint-strict` and `test`.

## How it works

**Planning.** Drones are planned one at a time. Each drone looks for the
path that gets it to the goal the earliest. It searches over pairs of
(zone, turn), using A*. While it searches, it avoids the zones and
connections that earlier drones have already booked for a given turn. If
nothing is free, it simply waits. The start zone has no limit, so a drone
can always wait there, which means the planner never gets stuck.

When two paths arrive at the same time, the drone picks the one that
waits at the start instead of in the middle of the map, and the one that
goes through priority zones. A few variations of these rules are tried,
and the best result is kept.

**Checking.** A separate simulator replays the plan turn by turn and
checks every rule. If something were wrong, the program would report it
instead of printing a bad answer.

**Lower bound.** To know whether a result is good, the program also
computes the smallest number of turns any plan could possibly need. It
does this with a max-flow on a copy of the map for each turn. If the
plan hits that number, it can't be improved.

No graph library is used. The A* search and the max-flow (Dinic's
algorithm) are written from scratch.

A few rules the subject leaves open, and what I chose:

- A drone flying into a restricted zone takes up the connection for both
  of its turns, and it can't stop halfway.
- A drone leaving a zone frees its spot on the same turn.
- While in flight, a drone is printed as `D1-zoneA-zoneB`.

## Results

| Map | Target | My result |
| --- | ---: | ---: |
| easy (3 maps) | 6 / 8 / 6 | 4 / 4 / 4 |
| medium (3 maps) | 12 / 15 / 12 | 8 / 15 / 7 |
| hard (3 maps) | 30 / 35 / 45 | 13 / 16 / 26 |
| challenger | 45 (record) | 43 |

Most of these match the lower bound, so they are the best possible.

## Visual mode

Zone names are printed in the color given in the map. With `--visual`,
the map is drawn as a small grid after every turn, based on the zone
coordinates. Each cell shows how many drones are in that zone, so you can
watch the queues build up and clear. The start and end zones are shown
in brackets: the start shows drones still waiting, and the end shows
drones delivered.

## Example

```
$ python3 fly_in.py maps/easy/02_simple_fork.txt
D1-junction D2-junction
D1-path_a D2-path_b D3-junction D4-junction
D1-goal D2-goal D3-path_a D4-path_b
D3-goal D4-goal
```

Each line is one turn. `D1-junction` means drone 1 moved to `junction`
that turn. Drones that wait are not shown.

## Resources

- D. Silver, *Cooperative Pathfinding* (2005): planning with a
  reservation table
- Multi-agent pathfinding overview: https://mapf.info
- Dinic's algorithm: https://cp-algorithms.com/graph/dinic.html
- A* search: https://en.wikipedia.org/wiki/A*_search_algorithm
- Python, mypy and flake8 documentation

**AI usage:** I used an AI assistant to understand the subject, compare
algorithm ideas, and help write parts of the code, tests and docs. I went
through everything, ran it on all the maps, and tested the edge cases
myself. More technical notes are in [docs/DETAILS.md](docs/DETAILS.md).
