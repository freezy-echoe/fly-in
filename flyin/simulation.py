"""Turn-by-turn simulation that validates a schedule and records it."""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass, field

from flyin.models import DroneNetwork, Position, Trajectory
from flyin.rules import MoveError, MoveRules


class SimulationError(Exception):
    """Raised when a schedule breaks a rule of the simulation."""


@dataclass(frozen=True)
class Move:
    """One drone movement printed in the output (``D<id>-<label>``)."""

    drone: int
    label: str
    zone: str
    in_flight: bool

    def __str__(self) -> str:
        """Return the output token, for example ``D3-roof1``."""
        return f"D{self.drone}-{self.label}"


@dataclass
class Snapshot:
    """Where every undelivered drone is at the end of a turn."""

    turn: int
    zones: dict[str, list[int]] = field(default_factory=dict)
    flights: list[tuple[int, Position]] = field(default_factory=list)
    delivered: int = 0


@dataclass
class SimulationResult:
    """A validated simulation and its statistics."""

    turns: list[list[Move]]
    snapshots: list[Snapshot]
    arrival_turns: list[int]
    path_costs: list[int]
    priority_visits: int

    @property
    def turn_count(self) -> int:
        """Return the number of turns needed to deliver every drone."""
        return len(self.turns)

    @property
    def total_moves(self) -> int:
        """Return the number of printed movements."""
        return sum(len(moves) for moves in self.turns)

    @property
    def average_arrival(self) -> float:
        """Return the mean number of turns a drone needs to arrive."""
        if not self.arrival_turns:
            return 0.0
        return sum(self.arrival_turns) / len(self.arrival_turns)

    @property
    def moves_per_turn(self) -> float:
        """Return the mean number of drones moving per turn."""
        if not self.turns:
            return 0.0
        return self.total_moves / len(self.turns)

    @property
    def total_path_cost(self) -> int:
        """Return the sum of weighted movement costs of all drones."""
        return sum(self.path_costs)


class Simulator:
    """Replay trajectories turn by turn and enforce every rule."""

    def __init__(self, network: DroneNetwork) -> None:
        """Prepare a simulator for ``network``."""
        self._network = network
        self._rules = MoveRules(network)

    def run(self, schedule: list[Trajectory]) -> SimulationResult:
        """Validate a schedule and build the per-turn output.

        Args:
            schedule: One trajectory per drone; drone ``i`` is ``D<i+1>``.

        Returns:
            The validated simulation.

        Raises:
            SimulationError: If any rule is broken.
        """
        net = self._network
        if len(schedule) != net.nb_drones:
            raise SimulationError(
                f"expected {net.nb_drones} drones, got {len(schedule)}"
            )
        for drone, path in enumerate(schedule, start=1):
            self._check_endpoints(drone, path)
        last_turn = max(len(path) - 1 for path in schedule)
        turns: list[list[Move]] = []
        snapshots = [self._snapshot(schedule, 0)]
        for turn in range(1, last_turn + 1):
            turns.append(self._play_turn(schedule, turn))
            snapshots.append(self._snapshot(schedule, turn))
        return SimulationResult(
            turns=turns,
            snapshots=snapshots,
            arrival_turns=[len(path) - 1 for path in schedule],
            path_costs=[self._path_cost(path) for path in schedule],
            priority_visits=sum(
                self._priority_visits(path) for path in schedule
            ),
        )

    def _check_endpoints(self, drone: int, path: Trajectory) -> None:
        """Check a trajectory starts at the start and ends delivered."""
        net = self._network
        if len(path) < 2:
            raise SimulationError(f"D{drone} never leaves the start")
        if path[0] != Position(net.start):
            raise SimulationError(f"D{drone} does not begin at the start")
        if path[-1] != Position(net.end):
            raise SimulationError(f"D{drone} does not reach the end")
        for pos in path[:-1]:
            if pos.zone == net.end and not pos.in_flight:
                raise SimulationError(f"D{drone} moves after delivery")

    def _play_turn(self, schedule: list[Trajectory], turn: int) -> list[Move]:
        """Check every rule for one turn and list its movements."""
        net = self._network
        moves: list[Move] = []
        zone_count: dict[str, int] = defaultdict(int)
        link_count: dict[int, int] = defaultdict(int)
        for drone, path in enumerate(schedule, start=1):
            if turn >= len(path):
                continue
            before, after = path[turn - 1], path[turn]
            try:
                self._rules.check(before, after)
            except MoveError as exc:
                raise SimulationError(f"turn {turn}, D{drone}: {exc}")
            link = self._rules.link_used(before, after)
            if link is not None:
                link_count[link.index] += 1
                if link_count[link.index] > link.max_link_capacity:
                    raise SimulationError(
                        f"turn {turn}: connection {link.name} carries more "
                        f"than {link.max_link_capacity} drone(s)"
                    )
            if not after.in_flight:
                zone_count[after.zone] += 1
                cap = net.capacity(after.zone)
                if cap is not None and zone_count[after.zone] > cap:
                    raise SimulationError(
                        f"turn {turn}: zone {after.zone} holds more "
                        f"than {cap} drone(s)"
                    )
            if before != after:
                label = after.via.name if after.via else after.zone
                moves.append(Move(drone, label, after.zone, after.in_flight))
        return moves

    def _snapshot(self, schedule: list[Trajectory], turn: int) -> Snapshot:
        """Record where each drone stands after ``turn``."""
        snap = Snapshot(turn=turn)
        for drone, path in enumerate(schedule, start=1):
            if turn >= len(path) - 1:
                snap.delivered += 1
                continue
            pos = path[turn]
            if pos.in_flight:
                snap.flights.append((drone, pos))
            else:
                snap.zones.setdefault(pos.zone, []).append(drone)
        return snap

    def _path_cost(self, path: Trajectory) -> int:
        """Return the weighted cost of the moves of one trajectory."""
        cost = 0
        for before, after in zip(path, path[1:]):
            if before.in_flight:
                continue
            if before.zone != after.zone or after.in_flight:
                cost += self._network.zone(after.zone).move_cost
        return cost

    def _priority_visits(self, path: Trajectory) -> int:
        """Count how many priority zones a trajectory enters."""
        visits = 0
        for before, after in zip(path, path[1:]):
            if before.zone != after.zone and not after.in_flight:
                if self._network.zone(after.zone).is_priority:
                    visits += 1
        return visits
