"""Host connection adapters; separate from numerical flight routines."""

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from miniflight import Command, State


class BaseTarget:
    commands: frozenset[type] = frozenset()
    state: "State | None" = None

    def connect(self) -> None:
        raise NotImplementedError

    def disconnect(self) -> None:
        raise NotImplementedError

    def read(self, timeout=1.0) -> "State | None":
        """Receive and publish observations; each sample may be unavailable."""
        raise NotImplementedError

    def send(self, command: "Command") -> None:
        raise NotImplementedError

    def arm(self) -> None:
        raise NotImplementedError

    def disarm(self) -> None:
        raise NotImplementedError
