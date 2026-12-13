"""Domain model: zones, connections, positions and the drone network."""

from __future__ import annotations

import heapq
from dataclasses import dataclass
from enum import Enum


class ZoneType(Enum):
    """The four kinds of zone a map may declare."""

    NORMAL = "normal"
    BLOCKED = "blocked"
    RESTRICTED = "restricted"
    PRIORITY = "priority"


@dataclass(frozen=True)
class Zone:
    """A node of the network (hub) where drones can stand.

    Attributes:
        name: Unique zone name (no dashes, no spaces).
        x: Integer x coordinate, used for display only.
        y: Integer y coordinate, used for display only.
        zone_type: Movement rule for entering this zone.
        color: Optional display color (any single word).
        max_drones: How many drones may stand here at the same time.
    """

    name: str
    x: int
    y: int
    zone_type: ZoneType = ZoneType.NORMAL
    color: str | None = None
    max_drones: int = 1

    @property
    def is_blocked(self) -> bool:
        """Return True when drones may never enter this zone."""
        return self.zone_type is ZoneType.BLOCKED

    @property
    def is_restricted(self) -> bool:
        """Return True when entering this zone takes two turns."""
        return self.zone_type is ZoneType.RESTRICTED

    @property
    def is_priority(self) -> bool:
        """Return True when pathfinding should prefer this zone."""
        return self.zone_type is ZoneType.PRIORITY

    @property
    def move_cost(self) -> int:
        """Return the number of turns needed to enter this zone."""
        return 2 if self.is_restricted else 1


@dataclass(frozen=True)
class Connection:
    """A bidirectional link between two zones.

    Attributes:
        index: Position of the connection in the map (stable identifier).
        zone_a: First endpoint, as written in the map file.
        zone_b: Second endpoint, as written in the map file.
        max_link_capacity: Drones allowed on the link during one turn.
    """

    index: int
    zone_a: str
    zone_b: str
    max_link_capacity: int = 1

    @property
    def name(self) -> str:
        """Return the connection name used in the output (``a-b``)."""
        return f"{self.zone_a}-{self.zone_b}"

    def other(self, zone: str) -> str:
        """Return the endpoint that is not ``zone``.

        Args:
            zone: One endpoint of this connection.

        Returns:
            The opposite endpoint.

        Raises:
            ValueError: If ``zone`` is not an endpoint.
        """
        if zone == self.zone_a:
            return self.zone_b
        if zone == self.zone_b:
            return self.zone_a
        raise ValueError(f"{zone} is not an endpoint of {self.name}")

    def joins(self, first: str, second: str) -> bool:
        """Return True when the connection links the two zones."""
        return {first, second} == {self.zone_a, self.zone_b}


@dataclass(frozen=True)
class Position:
    """Where a drone is at the end of a turn.

    A drone either stands in ``zone`` (``via`` is None) or is flying
    towards the restricted zone ``zone`` along the connection ``via``.
    """

    zone: str
    via: Connection | None = None

    @property
    def in_flight(self) -> bool:
        """Return True while the drone is on a connection."""
        return self.via is not None


Trajectory = list[Position]
"""Positions of one drone, index = simulation state (0 = start)."""


class DroneNetwork:
    """The parsed map: zones, connections, start, end and fleet size."""

    def __init__(
        self,
        nb_drones: int,
        zones: dict[str, Zone],
        connections: list[Connection],
        start: str,
        end: str,
    ) -> None:
        """Build the network and its adjacency lists.

        Args:
            nb_drones: Number of drones to deliver.
            zones: All zones by name.
            connections: All connections in file order.
            start: Name of the start zone.
            end: Name of the end zone.
        """
        self.nb_drones: int = nb_drones
        self.zones: dict[str, Zone] = zones
        self.connections: list[Connection] = connections
        self.start: str = start
        self.end: str = end
        self._adjacency: dict[str, list[tuple[Connection, Zone]]] = {
            name: [] for name in zones
        }
        for conn in connections:
            first = zones[conn.zone_a]
            second = zones[conn.zone_b]
            if first.is_blocked or second.is_blocked:
                continue
            self._adjacency[first.name].append((conn, second))
            self._adjacency[second.name].append((conn, first))

    def zone(self, name: str) -> Zone:
        """Return the zone called ``name``."""
        return self.zones[name]

    def neighbours(self, name: str) -> list[tuple[Connection, Zone]]:
        """Return the reachable (connection, zone) pairs next to a zone."""
        return self._adjacency[name]

    def capacity(self, name: str) -> int | None:
        """Return the zone capacity, or None when it is unlimited."""
        if name in (self.start, self.end):
            return None
        return self.zones[name].max_drones

    def connection_between(self, first: str, second: str) -> Connection | None:
        """Return the usable connection joining two zones, if any."""
        for conn, other in self._adjacency[first]:
            if other.name == second:
                return conn
        return None

    def turns_to_end(self) -> dict[str, int]:
        """Return the minimum number of turns from each zone to the end.

        This ignores other drones, so it is a lower bound used as the
        A* heuristic. Zones that cannot reach the end are omitted.
        """
        dist: dict[str, int] = {self.end: 0}
        heap: list[tuple[int, str]] = [(0, self.end)]
        while heap:
            cost, name = heapq.heappop(heap)
            if cost > dist.get(name, cost):
                continue
            step = self.zones[name].move_cost
            for _conn, other in self._adjacency[name]:
                if other.name == self.end:
                    continue
                new_cost = cost + step
                if new_cost < dist.get(other.name, new_cost + 1):
                    dist[other.name] = new_cost
                    heapq.heappush(heap, (new_cost, other.name))
        return dist
