"""Map file parser with line-precise error reporting."""

from __future__ import annotations

import re
from pathlib import Path

from flyin.models import Connection, DroneNetwork, Zone, ZoneType


class ParseError(Exception):
    """Raised when a map file is invalid.

    Attributes:
        line: 1-based line number of the problem (0 when it concerns
            the whole file).
        reason: Human-readable cause.
    """

    def __init__(self, line: int, reason: str) -> None:
        """Store the line and reason and build the message."""
        self.line: int = line
        self.reason: str = reason
        where = f"line {line}" if line > 0 else "map"
        super().__init__(f"{where}: {reason}")


_LINE_RE = re.compile(r"^([a-z_]+)\s*:\s*(.*)$")
_INT_RE = re.compile(r"^[+-]?\d+$")
_POSITIVE_RE = re.compile(r"^\+?\d+$")

_ZONE_KEYS = {"zone", "color", "max_drones"}
_LINK_KEYS = {"max_link_capacity"}


class MapParser:
    """Turn the text of a map file into a :class:`DroneNetwork`."""

    def __init__(self) -> None:
        """Prepare an empty parser state."""
        self._reset()

    def _reset(self) -> None:
        """Forget everything parsed so far."""
        self._nb_drones: int | None = None
        self._zones: dict[str, Zone] = {}
        self._connections: list[Connection] = []
        self._seen_links: set[frozenset[str]] = set()
        self._start: str | None = None
        self._end: str | None = None

    def parse_file(self, path: str | Path) -> DroneNetwork:
        """Read and parse a map file.

        Args:
            path: Location of the map file.

        Returns:
            The parsed network.

        Raises:
            ParseError: If the file cannot be read or is invalid.
        """
        try:
            with open(path, encoding="utf-8") as handle:
                text = handle.read()
        except OSError as exc:
            raise ParseError(0, f"cannot read '{path}': {exc.strerror}")
        except UnicodeDecodeError:
            raise ParseError(0, f"'{path}' is not a UTF-8 text file")
        return self.parse_text(text)

    def parse_text(self, text: str) -> DroneNetwork:
        """Parse the full content of a map file.

        Args:
            text: Map file content.

        Returns:
            The parsed network.

        Raises:
            ParseError: On the first invalid line.
        """
        self._reset()
        for number, raw in enumerate(text.splitlines(), start=1):
            line = self._strip_comment(raw).strip()
            if line:
                self._parse_line(number, line)
        return self._build()

    @staticmethod
    def _strip_comment(raw: str) -> str:
        """Remove a ``#`` comment that is not inside brackets."""
        depth = 0
        for index, char in enumerate(raw):
            if char == "[":
                depth += 1
            elif char == "]":
                depth -= 1
            elif char == "#" and depth <= 0:
                return raw[:index]
        return raw

    def _parse_line(self, number: int, line: str) -> None:
        """Dispatch one meaningful line to the right handler."""
        match = _LINE_RE.match(line)
        if match is None:
            raise ParseError(number, f"cannot understand '{line}'")
        key, value = match.group(1), match.group(2).strip()
        if self._nb_drones is None and key != "nb_drones":
            raise ParseError(
                number, "the first line must be 'nb_drones: <number>'"
            )
        if key == "nb_drones":
            self._parse_nb_drones(number, value)
        elif key in ("start_hub", "end_hub", "hub"):
            self._parse_zone(number, key, value)
        elif key == "connection":
            self._parse_connection(number, value)
        else:
            raise ParseError(number, f"unknown line type '{key}'")

    def _parse_nb_drones(self, number: int, value: str) -> None:
        """Parse ``nb_drones: <positive integer>``."""
        if self._nb_drones is not None:
            raise ParseError(number, "nb_drones is defined twice")
        count = self._positive(number, "nb_drones", value)
        self._nb_drones = count

    def _parse_zone(self, number: int, kind: str, value: str) -> None:
        """Parse a ``start_hub``, ``end_hub`` or ``hub`` definition."""
        body, meta = self._split_metadata(number, value)
        parts = body.split()
        if len(parts) != 3:
            raise ParseError(
                number, f"expected '{kind}: <name> <x> <y> [metadata]'"
            )
        name, x_text, y_text = parts
        if "-" in name:
            raise ParseError(number, f"zone name '{name}' contains a dash")
        if name in self._zones:
            raise ParseError(number, f"zone '{name}' is defined twice")
        for axis, text in (("x", x_text), ("y", y_text)):
            if not _INT_RE.match(text):
                raise ParseError(
                    number, f"{axis} coordinate '{text}' is not an integer"
                )
        tags = self._parse_tags(number, meta, _ZONE_KEYS)
        zone_type = self._zone_type(number, tags.get("zone", "normal"))
        is_terminal = kind in ("start_hub", "end_hub")
        max_drones = 1
        if "max_drones" in tags and not is_terminal:
            max_drones = self._positive(
                number, "max_drones", tags["max_drones"]
            )
        if is_terminal and zone_type is ZoneType.BLOCKED:
            raise ParseError(number, f"the {kind} cannot be blocked")
        self._zones[name] = Zone(
            name=name,
            x=int(x_text),
            y=int(y_text),
            zone_type=zone_type,
            color=tags.get("color"),
            max_drones=max_drones,
        )
        if kind == "start_hub":
            if self._start is not None:
                raise ParseError(number, "there is more than one start_hub")
            self._start = name
        elif kind == "end_hub":
            if self._end is not None:
                raise ParseError(number, "there is more than one end_hub")
            self._end = name

    def _parse_connection(self, number: int, value: str) -> None:
        """Parse ``connection: <zone1>-<zone2> [metadata]``."""
        body, meta = self._split_metadata(number, value)
        parts = body.split()
        if len(parts) != 1 or parts[0].count("-") != 1:
            raise ParseError(
                number, "expected 'connection: <zone1>-<zone2> [metadata]'"
            )
        first, second = parts[0].split("-")
        for name in (first, second):
            if not name:
                raise ParseError(number, "a connection end is empty")
            if name not in self._zones:
                raise ParseError(
                    number, f"connection uses undefined zone '{name}'"
                )
        if first == second:
            raise ParseError(number, f"zone '{first}' is linked to itself")
        key = frozenset((first, second))
        if key in self._seen_links:
            raise ParseError(
                number, f"connection {first}-{second} is defined twice"
            )
        tags = self._parse_tags(number, meta, _LINK_KEYS)
        capacity = 1
        if "max_link_capacity" in tags:
            capacity = self._positive(
                number, "max_link_capacity", tags["max_link_capacity"]
            )
        self._seen_links.add(key)
        self._connections.append(
            Connection(len(self._connections), first, second, capacity)
        )

    @staticmethod
    def _split_metadata(number: int, value: str) -> tuple[str, str | None]:
        """Split ``body [meta]`` into the body and the bracket content."""
        if "[" not in value and "]" not in value:
            return value, None
        opening = value.find("[")
        if opening == -1 or not value.endswith("]"):
            raise ParseError(number, "metadata must be enclosed in [...]")
        inner = value[opening + 1:-1]
        if "[" in inner or "]" in inner:
            raise ParseError(number, "only one [...] metadata block allowed")
        return value[:opening], inner

    @staticmethod
    def _parse_tags(
        number: int, meta: str | None, allowed: set[str]
    ) -> dict[str, str]:
        """Parse ``key=value`` tags and check they are allowed."""
        tags: dict[str, str] = {}
        if meta is None:
            return tags
        for token in meta.split():
            key, sep, val = token.partition("=")
            if not sep or not key or not val:
                raise ParseError(
                    number, f"metadata '{token}' must look like key=value"
                )
            if key not in allowed:
                names = ", ".join(sorted(allowed))
                raise ParseError(
                    number, f"unknown metadata '{key}' (allowed: {names})"
                )
            if key in tags:
                raise ParseError(number, f"metadata '{key}' is repeated")
            tags[key] = val
        return tags

    @staticmethod
    def _zone_type(number: int, text: str) -> ZoneType:
        """Convert a zone type name, rejecting unknown ones."""
        try:
            return ZoneType(text)
        except ValueError:
            raise ParseError(
                number,
                f"invalid zone type '{text}' "
                "(expected normal, blocked, restricted or priority)",
            )

    @staticmethod
    def _positive(number: int, label: str, text: str) -> int:
        """Parse a strictly positive integer."""
        if not _POSITIVE_RE.match(text) or int(text) <= 0:
            raise ParseError(
                number, f"{label} must be a positive integer, got '{text}'"
            )
        return int(text)

    def _build(self) -> DroneNetwork:
        """Check whole-file rules and create the network."""
        if self._nb_drones is None:
            raise ParseError(0, "the map is empty (no nb_drones line)")
        if self._start is None:
            raise ParseError(0, "there is no start_hub")
        if self._end is None:
            raise ParseError(0, "there is no end_hub")
        return DroneNetwork(
            nb_drones=self._nb_drones,
            zones=dict(self._zones),
            connections=list(self._connections),
            start=self._start,
            end=self._end,
        )
