"""Tests for the parser, the rules and the solver (not graded)."""

from __future__ import annotations

from pathlib import Path

import pytest

from flyin.models import Position
from flyin.parser import MapParser, ParseError
from flyin.simulation import SimulationError, Simulator
from flyin.solver import FlyInSolver

ROOT = Path(__file__).resolve().parent.parent
MAPS = ROOT / "maps"

TARGETS = {
    "easy/01_linear_path.txt": 6,
    "easy/02_simple_fork.txt": 8,
    "easy/03_basic_capacity.txt": 6,
    "medium/01_dead_end_trap.txt": 12,
    "medium/02_circular_loop.txt": 15,
    "medium/03_priority_puzzle.txt": 12,
    "hard/01_maze_nightmare.txt": 30,
    "hard/02_capacity_hell.txt": 35,
    "hard/03_ultimate_challenge.txt": 45,
    "challenger/01_the_impossible_dream.txt": 44,
}

LINE = """nb_drones: 2
start_hub: s 0 0
hub: m 1 0
end_hub: e 2 0
connection: s-m
connection: m-e
"""


@pytest.mark.parametrize("name,target", sorted(TARGETS.items()))
def test_official_maps_meet_targets(name: str, target: int) -> None:
    """Every provided map is solved validly within its target."""
    network = MapParser().parse_file(MAPS / name)
    report = FlyInSolver(network, time_budget=1.0).solve()
    assert report.best.result.turn_count <= target
    if report.lower_bound is not None:
        assert report.lower_bound <= report.best.result.turn_count


@pytest.mark.parametrize("path", sorted((MAPS / "invalid").glob("*.txt")))
def test_invalid_maps_are_rejected(path: Path) -> None:
    """Each invalid map raises a parse error or has no route."""
    try:
        network = MapParser().parse_file(path)
    except ParseError:
        return
    with pytest.raises(Exception):
        FlyInSolver(network).solve()


def test_parse_error_reports_line() -> None:
    """The parse error names the offending line."""
    with pytest.raises(ParseError) as info:
        MapParser().parse_text(LINE + "connection: s-x\n")
    assert info.value.line == 7


def test_terminal_capacity_is_ignored() -> None:
    """max_drones on start/end is accepted and ignored."""
    text = LINE.replace("start_hub: s 0 0", "start_hub: s 0 0 [max_drones=0]")
    network = MapParser().parse_text(text)
    assert network.capacity("s") is None


def test_simulator_rejects_overfull_zone() -> None:
    """Two drones may not stand in a capacity-1 zone."""
    network = MapParser().parse_text(LINE)
    s, m, e = Position("s"), Position("m"), Position("e")
    with pytest.raises(SimulationError):
        Simulator(network).run([[s, m, e], [s, m, e]])


def test_simulator_accepts_follow_the_leader() -> None:
    """A drone may enter a zone another drone leaves on the same turn."""
    network = MapParser().parse_text(LINE)
    s, m, e = Position("s"), Position("m"), Position("e")
    result = Simulator(network).run([[s, m, e], [s, s, m, e]])
    assert result.turn_count == 3


def test_restricted_flight_must_land() -> None:
    """A flight towards a restricted zone lands on the next turn."""
    text = LINE.replace("hub: m 1 0", "hub: m 1 0 [zone=restricted]")
    network = MapParser().parse_text(text)
    link = network.connection_between("s", "m")
    assert link is not None
    s, e = Position("s"), Position("e")
    fly, m = Position("m", via=link), Position("m")
    ok = Simulator(network).run([[s, fly, m, e], [s, s, s, fly, m, e]])
    assert ok.turns[0][0].label == "s-m"
    with pytest.raises(SimulationError):
        Simulator(network).run([[s, fly, fly, m, e], [s, s, s, fly, m, e]])
    with pytest.raises(SimulationError):
        Simulator(network).run([[s, m, e], [s, s, fly, m, e]])
