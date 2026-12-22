import importlib
from pathlib import Path
from typing import TYPE_CHECKING

from miniflight import Command, Frame, State

if TYPE_CHECKING:
    from target.aigp.client import Packet
    from target.aigp.native import NativeRaceState


class BaseController:
    command_sent = None  # Optional callback for programs that predict motion from sent commands.

    def step(self, state: State | None, telemetry: tuple["Packet", ...], frames: tuple[Frame, ...],
             race_state: "NativeRaceState | None") -> Command | None:
        """Return a command from this tick's observations and raw AI-GP events.

        State holds the samples accepted by the target. Telemetry and frames
        contain new arrivals only. The controller owns its control history.
        Inputs arrive before GO and at finish. The runner gates command sending.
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
