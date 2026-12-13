"""Command-line entry point."""

from __future__ import annotations

import argparse
import os
import sys
import time

from flyin.parser import MapParser, ParseError
from flyin.planner import PlanningError
from flyin.solver import FlyInSolver
from flyin.visualizer import Palette, TerminalVisualizer


class FlyInApp:
    """Parse arguments, solve the map and print the simulation."""

    def __init__(self, argv: list[str] | None = None) -> None:
        """Read the command line."""
        self._args = self._build_parser().parse_args(argv)

    @staticmethod
    def _build_parser() -> argparse.ArgumentParser:
        """Describe the accepted options."""
        parser = argparse.ArgumentParser(
            prog="fly_in",
            description="Route every drone from the start zone to the end "
                        "zone in as few turns as possible.",
        )
        parser.add_argument("map", help="path to a map file")
        parser.add_argument(
            "-v", "--visual", action="store_true",
            help="draw the network after every turn",
        )
        parser.add_argument(
            "-s", "--stats", action="store_true",
            help="print statistics after the simulation",
        )
        parser.add_argument(
            "--delay", type=float, default=0.0, metavar="SECONDS",
            help="pause between turns in visual mode (animation)",
        )
        parser.add_argument(
            "--budget", type=float, default=2.0, metavar="SECONDS",
            help="time allowed for extra search (default: 2)",
        )
        color = parser.add_mutually_exclusive_group()
        color.add_argument(
            "--color", dest="color", action="store_true", default=None,
            help="always use colors",
        )
        color.add_argument(
            "--no-color", dest="color", action="store_false",
            help="never use colors",
        )
        return parser

    def _use_color(self) -> bool:
        """Decide whether to emit ANSI colors."""
        if self._args.color is not None:
            return bool(self._args.color)
        if os.environ.get("NO_COLOR"):
            return False
        return sys.stdout.isatty()

    def run(self) -> int:
        """Run the program and return the process exit code."""
        args = self._args
        try:
            network = MapParser().parse_file(args.map)
            report = FlyInSolver(network, args.budget).solve()
        except (ParseError, PlanningError, RuntimeError) as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 1
        color = self._use_color()
        if color and os.name == "nt":
            os.system("")  # turns on ANSI escape codes in Windows consoles
        view = TerminalVisualizer(network, Palette(color))
        result = report.best.result
        if args.visual:
            print(view.format_header(report))
            print(view.format_frame(result.snapshots[0], []))
            for index, moves in enumerate(result.turns, start=1):
                if args.delay > 0:
                    time.sleep(args.delay)
                print(view.format_frame(result.snapshots[index], moves))
        else:
            for moves in result.turns:
                print(view.format_turn(moves))
        if args.visual or args.stats:
            print()
            print(view.format_summary(report))
        return 0


def main(argv: list[str] | None = None) -> int:
    """Run Fly-in and return its exit code."""
    try:
        return FlyInApp(argv).run()
    except KeyboardInterrupt:
        print("\nInterrupted.", file=sys.stderr)
        return 130
