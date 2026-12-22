from dataclasses import dataclass
import importlib
from pathlib import Path
from typing import TYPE_CHECKING

from miniflight import Command, Frame, Ned, State

if TYPE_CHECKING:
    from target.aigp.client import Packet
    from target.aigp.native import NativeRaceState


@dataclass(frozen=True)
class Gate:
    """Published NED gate position, wxyz orientation and overall bounds in metres."""

    id: int
    position: Ned  # native actor/mesh pivot
    orientation: tuple[float, float, float, float]
    width: float  # reported overall width in metres
    height: float  # reported overall height in metres


class BaseController:
    command_sent = None  # Optional callback for programs that predict motion from sent commands.

    def step(self, state, telemetry, frames, race_state):
        """Keep the three-argument update API for controllers that consume raw AI-GP events."""
        return self.update(telemetry, frames, race_state)

    def update(self, telemetry: tuple["Packet", ...], frames: tuple[Frame, ...],
               race_state: "NativeRaceState | None") -> Command | None:
        """Read vehicle.state and return a command; AIGP events remain available.

        telemetry retains ordered MAVLink packets, full fields and source clocks.
        Packet.decoded contains RaceTelemetry, or TrackInfo when its transfer completes.
        Packet.privileged labels native pose and course traffic.
        frames contains newly completed BGR images, each with its own timestamp.
        Empty tuples mean no new arrivals. Vehicle exposes the accepted samples;
        the controller owns control history, such as integrals and references.
        Inputs arrive before GO and at finish; the runner gates command sending.
        race_state contains native GO, validity and separately derived mesh centers;
        None means it is unavailable. Published Gate fields remain unchanged.
        """
        raise NotImplementedError


class ProgramController(BaseController):
    """Adapt a portable update(state) program to the AI-GP race lifecycle."""

    def __init__(self, program):
        self.program = program
        self.command_sent = getattr(program, "command_sent", None)

    def observations(self, state: State) -> State:
        return state

    def step(self, state: State | None, telemetry, frames, race_state) -> Command | None:
        if race_state is None or not race_state.started or race_state.completed:
            return None
        if state is None or state.rate_feedback is None:
            return None
        return self.program.update(self.observations(state))


def get_available_controllers():
    root = Path(__file__).parent
    return sorted(".".join(path.relative_to(root).with_suffix("").parts)
                  for path in root.rglob("*.py") if not path.stem.startswith("_"))


def load_controller(name):
    available = get_available_controllers()
    if "." not in name and name not in available:
        matches = [module for module in available if module.rsplit(".", 1)[-1] == name]
        if len(matches) > 1:
            raise ValueError(f"Ambiguous controller {name!r}. Choose one of {', '.join(matches)}")
        if matches:
            name = matches[0]
    module = f"{__name__}.{name}" if name in available or "." not in name else name
    controller = getattr(importlib.import_module(module), "Controller", None)
    if not isinstance(controller, type) or not issubclass(controller, BaseController):
        raise TypeError(f"{module} must export Controller(BaseController)")
    return controller


def update_controller(controller, state, telemetry, frames, race_state):
    if any(packet.data.get_type() == "COLLISION" for packet in telemetry):
        raise RuntimeError("native collision")
    return controller.step(state, telemetry, frames, race_state)
