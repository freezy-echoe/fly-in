"""Pick the best schedule among several planning strategies."""

from __future__ import annotations

import time
from dataclasses import dataclass

from flyin.bounds import TurnLowerBound
from flyin.models import DroneNetwork, Trajectory
from flyin.planner import SpaceTimePlanner, Strategy
from flyin.simulation import SimulationError, SimulationResult, Simulator

_BASE_STRATEGIES = (
    Strategy("lazy+priority"),
    Strategy("lazy", prefer_priority=False),
    Strategy("eager+priority", lazy=False),
    Strategy("eager", lazy=False, prefer_priority=False),
)

# Above this size (zones x turns) the lower bound is skipped for speed.
_BOUND_SIZE_LIMIT = 400_000

# Random restarts stop after this many attempts without improvement.
_PATIENCE = 50


@dataclass
class Candidate:
    """A validated schedule produced by one strategy."""

    strategy: str
    schedule: list[Trajectory]
    result: SimulationResult

    @property
    def score(self) -> tuple[int, int, int]:
        """Rank: fewer turns, then earlier arrivals, then more priority."""
        return (
            self.result.turn_count,
            sum(self.result.arrival_turns),
            -self.result.priority_visits,
        )


@dataclass
class SolveReport:
    """The chosen schedule and how it was found."""

    best: Candidate
    strategies_tried: int
    lower_bound: int | None
    seconds: float

    @property
    def is_optimal(self) -> bool:
        """Return True when the turn count equals the proven bound."""
        return self.lower_bound == self.best.result.turn_count


class FlyInSolver:
    """Run several strategies, validate them and keep the best."""

    def __init__(
        self, network: DroneNetwork, time_budget: float = 2.0
    ) -> None:
        """Configure the solver.

        Args:
            network: The parsed map.
            time_budget: Seconds allowed for extra randomised attempts.
        """
        self._network = network
        self._budget = time_budget
        self._simulator = Simulator(network)

    def solve(self) -> SolveReport:
        """Return the best validated schedule found.

        The four deterministic strategies always run. If the best one
        does not reach the lower bound, randomised tie-breaking is tried
        until the bound is met, the time budget is spent, or
        ``_PATIENCE`` attempts in a row bring nothing better.
        """
        began = time.perf_counter()
        candidates = [self._attempt(s) for s in _BASE_STRATEGIES]
        best = min(candidates, key=lambda c: c.score)
        tried = len(candidates)
        bound = self._lower_bound(best.result.turn_count)
        seed = 0
        stale = 0
        while (
            best.result.turn_count != bound
            and stale < _PATIENCE
            and time.perf_counter() - began < self._budget
        ):
            seed += 1
            candidate = self._attempt(Strategy(f"random#{seed}", seed=seed))
            tried += 1
            if candidate.score < best.score:
                best, stale = candidate, 0
            else:
                stale += 1
        return SolveReport(
            best=best,
            strategies_tried=tried,
            lower_bound=bound,
            seconds=time.perf_counter() - began,
        )

    def _attempt(self, strategy: Strategy) -> Candidate:
        """Plan with one strategy and validate the result."""
        schedule = SpaceTimePlanner(self._network, strategy).plan()
        try:
            result = self._simulator.run(schedule)
        except SimulationError as exc:
            raise RuntimeError(
                f"internal error, strategy {strategy.name} broke a rule: {exc}"
            ) from exc
        return Candidate(strategy.name, schedule, result)

    def _lower_bound(self, upper: int) -> int | None:
        """Return the max-flow lower bound, or None if too costly."""
        if len(self._network.zones) * upper > _BOUND_SIZE_LIMIT:
            return None
        return TurnLowerBound(self._network).minimum_turns(upper)
