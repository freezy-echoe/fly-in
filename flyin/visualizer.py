"""Colored terminal rendering of the simulation."""

from __future__ import annotations

import colorsys
import zlib

from flyin.models import DroneNetwork
from flyin.simulation import Move, SimulationResult, Snapshot
from flyin.solver import SolveReport

_RGB: dict[str, tuple[int, int, int]] = {
    "black": (110, 110, 110),
    "white": (240, 240, 240),
    "gray": (150, 150, 150),
    "grey": (150, 150, 150),
    "red": (235, 64, 52),
    "darkred": (170, 30, 30),
    "crimson": (220, 20, 60),
    "maroon": (176, 48, 96),
    "orange": (255, 150, 30),
    "brown": (176, 110, 60),
    "yellow": (245, 220, 40),
    "gold": (255, 200, 0),
    "green": (60, 200, 90),
    "lime": (150, 255, 60),
    "cyan": (40, 210, 230),
    "blue": (70, 130, 255),
    "purple": (170, 90, 230),
    "violet": (200, 120, 255),
    "magenta": (230, 60, 200),
    "pink": (255, 130, 190),
}

_RAINBOW = ("red", "orange", "yellow", "green", "blue", "violet")


class Palette:
    """Wrap text in 24-bit ANSI colors when color output is enabled."""

    def __init__(self, enabled: bool) -> None:
        """Enable or disable all coloring."""
        self.enabled: bool = enabled

    def rgb(self, color: str) -> tuple[int, int, int]:
        """Return the RGB triple of a color name.

        Unknown names get a stable color derived from their hash, so any
        single word is accepted as the subject requires.
        """
        known = _RGB.get(color.lower())
        if known is not None:
            return known
        hue = (zlib.crc32(color.encode()) % 360) / 360.0
        red, green, blue = colorsys.hsv_to_rgb(hue, 0.6, 0.95)
        return int(red * 255), int(green * 255), int(blue * 255)

    def paint(self, text: str, color: str | None) -> str:
        """Color ``text`` with the named color (``rainbow`` cycles)."""
        if not self.enabled or not color or not text:
            return text
        if color.lower() == "rainbow":
            return "".join(
                self.paint(char, _RAINBOW[i % len(_RAINBOW)])
                for i, char in enumerate(text)
            )
        red, green, blue = self.rgb(color)
        return f"\033[38;2;{red};{green};{blue}m{text}\033[0m"

    def bold(self, text: str) -> str:
        """Return ``text`` in bold."""
        return f"\033[1m{text}\033[0m" if self.enabled else text

    def dim(self, text: str) -> str:
        """Return ``text`` dimmed."""
        return f"\033[2m{text}\033[0m" if self.enabled else text


class TerminalVisualizer:
    """Build the text shown for each turn of a simulation."""

    _CELL = 4

    def __init__(self, network: DroneNetwork, palette: Palette) -> None:
        """Prepare a grid layout from the zone coordinates.

        Coordinates are rank-compressed, so maps with large or sparse
        coordinates still fit on screen.
        """
        self._net = network
        self._pal = palette
        xs = sorted({zone.x for zone in network.zones.values()})
        ys = sorted({zone.y for zone in network.zones.values()}, reverse=True)
        self._col = {x: index for index, x in enumerate(xs)}
        self._row = {y: index for index, y in enumerate(ys)}
        self._grid: dict[tuple[int, int], str] = {}
        for zone in network.zones.values():
            cell = (self._row[zone.y], self._col[zone.x])
            self._grid.setdefault(cell, zone.name)

    def zone_label(self, name: str) -> str:
        """Return a zone name painted in its own color."""
        return self._pal.paint(name, self._net.zone(name).color)

    def format_turn(self, moves: list[Move]) -> str:
        """Return the official output line for one turn, colored."""
        tokens = []
        for move in moves:
            label = move.label
            if not move.in_flight:
                label = self.zone_label(move.zone)
            tokens.append(f"D{move.drone}-{label}")
        return " ".join(tokens)

    def format_header(self, report: SolveReport) -> str:
        """Return a short description of the map and the plan."""
        net = self._net
        kinds: dict[str, int] = {}
        for zone in net.zones.values():
            key = zone.zone_type.value
            kinds[key] = kinds.get(key, 0) + 1
        mix = ", ".join(f"{count} {kind}" for kind, count in kinds.items())
        return "\n".join([
            self._pal.bold("Fly-in drone routing"),
            f"  drones: {net.nb_drones}   zones: {len(net.zones)} ({mix})"
            f"   connections: {len(net.connections)}",
            f"  route: {self.zone_label(net.start)} -> "
            f"{self.zone_label(net.end)}   plan: {report.best.strategy}",
            "",
            self._legend(),
            "",
        ])

    def format_frame(self, snapshot: Snapshot, moves: list[Move]) -> str:
        """Return the picture of the network after one turn."""
        pal = self._pal
        net = self._net
        title = (
            f"Turn {snapshot.turn:>3}  delivered "
            f"{snapshot.delivered}/{net.nb_drones}"
            f"  in flight {len(snapshot.flights)}"
        )
        lines = [pal.bold(title)]
        if moves:
            lines.append("  " + self.format_turn(moves))
        lines.extend("  " + row for row in self._grid_rows(snapshot))
        busy = [
            f"{self.zone_label(name)}:"
            + ",".join(f"D{d}" for d in drones)
            for name, drones in sorted(snapshot.zones.items())
            if name not in (net.start, net.end)
        ]
        if busy:
            lines.append("  " + pal.dim("zones  ") + "  ".join(busy))
        if snapshot.flights:
            flying = "  ".join(
                f"D{drone}>{self.zone_label(pos.zone)}"
                for drone, pos in snapshot.flights
            )
            lines.append("  " + pal.dim("flying ") + flying)
        return "\n".join(lines) + "\n"

    def format_summary(self, report: SolveReport) -> str:
        """Return the statistics block shown after the simulation."""
        res: SimulationResult = report.best.result
        if report.lower_bound is None:
            bound = "not computed (map too large)"
        elif report.is_optimal:
            bound = f"{report.lower_bound} -> proven optimal"
        else:
            bound = f"{report.lower_bound} (relaxed model)"
        rows = [
            ("turns", str(res.turn_count)),
            ("lower bound", bound),
            ("strategy", f"{report.best.strategy} "
                         f"({report.strategies_tried} tried, "
                         f"{report.seconds:.2f}s)"),
            ("drones moved per turn", f"{res.moves_per_turn:.2f}"),
            ("average turns per drone", f"{res.average_arrival:.2f}"),
            ("total path cost", str(res.total_path_cost)),
            ("priority zones entered", str(res.priority_visits)),
        ]
        width = max(len(name) for name, _ in rows)
        body = [f"  {name:<{width}}  {value}" for name, value in rows]
        return "\n".join([self._pal.bold("Summary"), *body])

    def _legend(self) -> str:
        """Explain the symbols used in the grid."""
        pal = self._pal
        return pal.dim(
            "grid: each cell is a zone at its coordinates; the number is "
            "the drones inside (start: waiting, end: delivered), "
            "'.' empty, 'x' blocked, R/P restricted/priority when empty"
        )

    def _grid_rows(self, snapshot: Snapshot) -> list[str]:
        """Draw zones on a grid with their current drone count."""
        rows = max(self._row.values()) + 1
        cols = max(self._col.values()) + 1
        lines = []
        for row in range(rows):
            cells = []
            for col in range(cols):
                name = self._grid.get((row, col))
                cells.append(self._cell(name, snapshot))
            lines.append("".join(cells).rstrip())
        return lines

    def _cell(self, name: str | None, snapshot: Snapshot) -> str:
        """Return one padded grid cell."""
        if name is None:
            return " " * self._CELL
        zone = self._net.zone(name)
        if name == self._net.end:
            count = snapshot.delivered
        else:
            count = len(snapshot.zones.get(name, []))
        if zone.is_blocked:
            text = "x"
        elif count > 0:
            text = str(count) if count < 100 else "++"
        elif zone.is_restricted:
            text = "R"
        elif zone.is_priority:
            text = "P"
        else:
            text = "."
        if name in (self._net.start, self._net.end):
            text = f"[{text}]"
        padded = text.center(self._CELL)
        if count > 0 or name in (self._net.start, self._net.end):
            return self._pal.bold(self._pal.paint(padded, zone.color))
        return self._pal.paint(padded, zone.color)
