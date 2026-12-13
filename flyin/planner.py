"""Cooperative space-time A* planner (prioritised planning).

Drones are planned one after the other. Each drone takes the path that
reaches the end zone the earliest, given the zones and connections
already reserved by the drones planned before it. Because the start
zone has unlimited capacity, a drone can always wait there until the
way is clear, so a plan always exists when the end is reachable.
"""

from __future__ import annotations

import heapq
import random
from collections import defaultdict
from dataclasses import dataclass

from flyin.models import Connection, DroneNetwork, Position, Trajectory
from flyin.rules import MoveRules


class PlanningError(Exception):
    """Raised when no route exists from the start to the end."""


@dataclass(frozen=True)
class Strategy:
    """Tie-breaking preferences among equally fast paths.

    Attributes:
        name: Short label shown in the statistics.
        lazy: Prefer waiting at the start over waiting mid-route, which
            keeps capacity-limited zones free for other drones.
        prefer_priority: Prefer paths through priority zones.
        seed: When set, add random noise to break remaining ties.
    """

    name: str
    lazy: bool = True
    prefer_priority: bool = True
    seed: int | None = None


class ReservationTable:
    """Zone and connection usage of the drones planned so far."""

    def __init__(self, network: DroneNetwork) -> None:
        """Create an empty table for ``network``."""
        self._network = network
        self._rules = MoveRules(network)
        self._zones: dict[tuple[str, int], int] = defaultdict(int)
        self._links: dict[tuple[int, int], int] = defaultdict(int)
        self.horizon: int = 0

    def zone_free(self, zone: str, state: int) -> bool:
        """Return True if one more drone fits in ``zone`` at ``state``."""
        cap = self._network.capacity(zone)
        return cap is None or self._zones[(zone, state)] < cap

    def link_free(self, link: Connection, turn: int) -> bool:
        """Return True if one more drone may use ``link`` on ``turn``."""
        return self._links[(link.index, turn)] < link.max_link_capacity

    def reserve(self, path: Trajectory) -> None:
        """Book every zone and connection a trajectory uses."""
        for state, pos in enumerate(path):
            if not pos.in_flight:
                self._zones[(pos.zone, state)] += 1
            if state > 0:
                link = self._rules.link_used(path[state - 1], pos)
                if link is not None:
                    self._links[(link.index, state)] += 1
        self.horizon = max(self.horizon, len(path) - 1)


_Key = tuple[str, int]
_Cost = tuple[float, ...]


class SpaceTimePlanner:
    """Plan the whole fleet with one :class:`Strategy`."""

    def __init__(self, network: DroneNetwork, strategy: Strategy) -> None:
        """Prepare the planner and the A* heuristic."""
        self._network = network
        self._strategy = strategy
        self._to_end = network.turns_to_end()
        self._rng = random.Random(strategy.seed)
        if network.start not in self._to_end:
            raise PlanningError(
                f"no route from {network.start} to {network.end}"
            )

    def plan(self) -> list[Trajectory]:
        """Return one trajectory per drone, in delivery order."""
        table = ReservationTable(self._network)
        schedule: list[Trajectory] = []
        for _ in range(self._network.nb_drones):
            path = self._plan_one(table)
            table.reserve(path)
            schedule.append(path)
        return schedule

    def _plan_one(self, table: ReservationTable) -> Trajectory:
        """Find the earliest-arriving path for one drone."""
        net = self._network
        limit = table.horizon + self._to_end[net.start] + 2
        start: _Key = (net.start, 0)
        best: dict[_Key, _Cost] = {start: (0.0, 0.0, 0.0, 0.0)}
        parent: dict[_Key, tuple[_Key, Connection | None]] = {}
        heap: list[tuple[int, _Cost, int, _Key]] = []
        counter = 0
        heapq.heappush(heap, (self._to_end[net.start], best[start], 0, start))
        while heap:
            _f, cost, _n, key = heapq.heappop(heap)
            if cost != best.get(key):
                continue
            zone, state = key
            if zone == net.end:
                return self._rebuild(key, parent)
            for nxt, link, extra in self._successors(table, zone, state):
                if nxt[1] > limit:
                    continue
                new_cost = tuple(a + b for a, b in zip(cost, extra))
                if nxt in best and best[nxt] <= new_cost:
                    continue
                best[nxt] = new_cost
                parent[nxt] = (key, link)
                counter += 1
                f_score = nxt[1] + self._to_end[nxt[0]]
                heapq.heappush(heap, (f_score, new_cost, counter, nxt))
        raise PlanningError(f"no route from {net.start} to {net.end}")

    def _successors(
        self, table: ReservationTable, zone: str, state: int
    ) -> list[tuple[_Key, Connection | None, _Cost]]:
        """List reachable (zone, state) pairs with their tie-break cost.

        The arrival time is the A* ``g`` value (the state). Among equally
        fast paths the cost tuple decides, in this order:

        1. lazy: turns spent outside the start (leave as late as
           possible); eager: turns spent at the start (leave at once);
        2. minus the number of priority zones entered;
        3. the number of moves (so a drone waits rather than wanders);
        4. random noise for the randomised strategies.
        """
        net = self._network
        strat = self._strategy
        result: list[tuple[_Key, Connection | None, _Cost]] = []
        if table.zone_free(zone, state + 1):
            at_start = zone == net.start
            timing = float(at_start != strat.lazy)
            result.append(((zone, state + 1), None, (timing, 0, 0, 0)))
        for link, target in net.neighbours(zone):
            if target.name not in self._to_end:
                continue
            arrive = state + target.move_cost
            if not table.zone_free(target.name, arrive):
                continue
            if not all(
                table.link_free(link, turn)
                for turn in range(state + 1, arrive + 1)
            ):
                continue
            timing = float(target.move_cost) if strat.lazy else 0.0
            bonus = -1.0 if strat.prefer_priority and target.is_priority else 0
            noise = self._rng.random() if strat.seed is not None else 0.0
            result.append(
                ((target.name, arrive), link, (timing, bonus, 1, noise))
            )
        return result

    def _rebuild(
        self, key: _Key, parent: dict[_Key, tuple[_Key, Connection | None]]
    ) -> Trajectory:
        """Turn the A* parent links into a list of positions."""
        steps: list[tuple[_Key, _Key, Connection | None]] = []
        while key in parent:
            prev, link = parent[key]
            steps.append((prev, key, link))
            key = prev
        steps.reverse()
        path: Trajectory = [Position(self._network.start)]
        for (_pz, ps), (zone, state), link in steps:
            if state - ps == 2 and link is not None:
                path.append(Position(zone, via=link))
            path.append(Position(zone))
        return path
