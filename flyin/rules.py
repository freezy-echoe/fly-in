"""Movement rules shared by the planner and the simulator.

Turn ``k`` moves every drone from its state ``k - 1`` position to its
state ``k`` position. The rules implemented here are:

* a zone holds at most ``max_drones`` drones at the end of a turn
  (start and end zones are unlimited);
* a drone leaving a zone frees its place for the same turn;
* entering a restricted zone takes two turns: on the first turn the
  drone moves onto the connection, on the second it must land;
* a connection is used during a turn by every drone crossing it, in
  either direction, including both turns of a restricted flight; at
  most ``max_link_capacity`` drones may use it per turn;
* a drone that reaches the end zone is delivered and disappears.
"""

from __future__ import annotations

from flyin.models import Connection, DroneNetwork, Position


class MoveError(Exception):
    """Raised when a transition between two positions is illegal."""


class MoveRules:
    """Decide whether a single-drone transition is legal."""

    def __init__(self, network: DroneNetwork) -> None:
        """Remember the network the rules apply to."""
        self._network = network

    def link_used(
        self, before: Position, after: Position
    ) -> Connection | None:
        """Return the connection a transition uses, or None for a wait.

        Args:
            before: Position at the end of the previous turn.
            after: Position at the end of this turn.

        Returns:
            The connection occupied during the turn, if any.
        """
        if before.via is not None:
            return before.via
        if after.via is not None:
            return after.via
        if before.zone == after.zone:
            return None
        return self._network.connection_between(before.zone, after.zone)

    def check(self, before: Position, after: Position) -> None:
        """Validate one turn of one drone.

        Args:
            before: Position at the end of the previous turn.
            after: Position at the end of this turn.

        Raises:
            MoveError: If the transition breaks a movement rule.
        """
        net = self._network
        if before.via is not None:
            if after.via is not None or after.zone != before.zone:
                raise MoveError(
                    f"drone flying to {before.zone} must land there now"
                )
            return
        if before.zone == net.end:
            raise MoveError("a delivered drone cannot move again")
        if after.via is not None:
            target = net.zone(after.zone)
            if not target.is_restricted:
                raise MoveError(f"{target.name} is not a restricted zone")
            if not after.via.joins(before.zone, after.zone):
                raise MoveError(
                    f"{after.via.name} does not join "
                    f"{before.zone} and {after.zone}"
                )
            return
        if before.zone == after.zone:
            return
        target = net.zone(after.zone)
        if target.is_blocked:
            raise MoveError(f"{target.name} is blocked")
        if target.is_restricted:
            raise MoveError(f"entering {target.name} takes two turns")
        if net.connection_between(before.zone, after.zone) is None:
            raise MoveError(
                f"no usable connection between {before.zone} "
                f"and {after.zone}"
            )
