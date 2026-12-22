"""Start the target-independent velocity program after native GO."""

from examples.velocity_ned import Program
from examples.aigp.controllers import ProgramController
from examples.aigp.simulator import AIGPSimulator


class Controller(ProgramController):
    targets = ("vq1.r1",)

    def __init__(self):
        super().__init__(Program())


if __name__ == "__main__":
    AIGPSimulator(Controller, "vq1.r1").rollout()
