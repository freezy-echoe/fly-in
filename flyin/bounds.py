"""Lower bound on the number of turns, from a time-expanded max-flow.

The network is copied once per simulation state. A drone path through
time becomes a path in this copied graph, so "can N drones arrive
within T turns?" becomes "is the maximum flow at least N?".

The graph slightly relaxes the rules (a restricted flight only counts
on its connection during its first turn), so the answer is a lower
bound: no valid schedule can finish in fewer turns. When the planner
reaches this bound, its solution is proven optimal.
"""

from __future__ import annotations

from collections import deque

from flyin.models import DroneNetwork


class FlowGraph:
    """A directed graph with integer capacities and Dinic's max-flow."""

    def __init__(self) -> None:
        """Create an empty graph."""
        self._adj: list[list[int]] = []
        self._to: list[int] = []
        self._cap: list[int] = []

    def add_node(self) -> int:
        """Add a node and return its id."""
        self._adj.append([])
        return len(self._adj) - 1

    def add_edge(self, tail: int, head: int, capacity: int) -> None:
        """Add an edge and its residual twin (stored at index ^ 1)."""
        self._adj[tail].append(len(self._to))
        self._to.append(head)
        self._cap.append(capacity)
        self._adj[head].append(len(self._to))
        self._to.append(tail)
        self._cap.append(0)

    def max_flow(self, source: int, sink: int, limit: int) -> int:
        """Return min(limit, maximum flow from ``source`` to ``sink``)."""
        total = 0
        while total < limit:
            level = self._levels(source, sink)
            if level[sink] < 0:
                break
            total += self._blocking_flow(source, sink, level, limit - total)
        return total

    def _levels(self, source: int, sink: int) -> list[int]:
        """Breadth-first search distances in the residual graph."""
        level = [-1] * len(self._adj)
        level[source] = 0
        queue = deque([source])
        while queue:
            node = queue.popleft()
            for edge in self._adj[node]:
                head = self._to[edge]
                if self._cap[edge] > 0 and level[head] < 0:
                    level[head] = level[node] + 1
                    queue.append(head)
        return level

    def _blocking_flow(
        self, source: int, sink: int, level: list[int], limit: int
    ) -> int:
        """Push flow along shortest residual paths (iterative DFS)."""
        pointer = [0] * len(self._adj)
        pushed = 0
        path: list[int] = []
        node = source
        while pushed < limit:
            if node == sink:
                amount = min(self._cap[e] for e in path)
                amount = min(amount, limit - pushed)
                for edge in path:
                    self._cap[edge] -= amount
                    self._cap[edge ^ 1] += amount
                pushed += amount
                path.clear()
                node = source
                continue
            advanced = False
            edges = self._adj[node]
            while pointer[node] < len(edges):
                edge = edges[pointer[node]]
                head = self._to[edge]
                if self._cap[edge] > 0 and level[head] == level[node] + 1:
                    path.append(edge)
                    node = head
                    advanced = True
                    break
                pointer[node] += 1
            if advanced:
                continue
            if node == source:
                break
            level[node] = -1
            edge = path.pop()
            node = self._to[edge ^ 1]
            pointer[node] += 1
        return pushed


class TurnLowerBound:
    """Compute the fewest turns any valid schedule could need."""

    def __init__(self, network: DroneNetwork) -> None:
        """Remember the network to analyse."""
        self._network = network

    def can_finish(self, turns: int) -> bool:
        """Return True if the relaxed model delivers everyone in time."""
        net = self._network
        drones = net.nb_drones
        graph = FlowGraph()
        source = graph.add_node()
        sink = graph.add_node()
        names = [name for name, z in net.zones.items() if not z.is_blocked]
        node_in: dict[tuple[str, int], int] = {}
        node_out: dict[tuple[str, int], int] = {}
        for state in range(turns + 1):
            for name in names:
                node_in[(name, state)] = graph.add_node()
                node_out[(name, state)] = graph.add_node()
                cap = net.capacity(name)
                graph.add_edge(
                    node_in[(name, state)],
                    node_out[(name, state)],
                    drones if cap is None else min(cap, drones),
                )
        graph.add_edge(source, node_in[(net.start, 0)], drones)
        for state in range(turns + 1):
            graph.add_edge(node_out[(net.end, state)], sink, drones)
            if state == turns:
                continue
            for name in names:
                if name != net.end:
                    graph.add_edge(
                        node_out[(name, state)],
                        node_in[(name, state + 1)],
                        drones,
                    )
            for link in net.connections:
                first = net.zone(link.zone_a)
                second = net.zone(link.zone_b)
                if first.is_blocked or second.is_blocked:
                    continue
                gate_in = graph.add_node()
                gate_out = graph.add_node()
                graph.add_edge(
                    gate_in, gate_out, min(link.max_link_capacity, drones)
                )
                for zone in (first, second):
                    if zone.name != net.end:
                        graph.add_edge(
                            node_out[(zone.name, state)], gate_in, drones
                        )
                    arrive = state + zone.move_cost
                    if arrive <= turns:
                        graph.add_edge(
                            gate_out, node_in[(zone.name, arrive)], drones
                        )
        return graph.max_flow(source, sink, drones) >= drones

    def minimum_turns(self, upper: int) -> int:
        """Binary-search the smallest feasible number of turns.

        Args:
            upper: A number of turns known to be achievable.

        Returns:
            The lower bound, never above ``upper``.
        """
        to_end = self._network.turns_to_end()
        low = to_end.get(self._network.start, upper)
        high = upper
        while low < high:
            middle = (low + high) // 2
            if self.can_finish(middle):
                high = middle
            else:
                low = middle + 1
        return low
