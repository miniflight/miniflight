"""Start the target-independent velocity program after native GO."""

from examples.velocity_ned import Program
from miniflight import VelocityNed
from target.aigp.controllers import ProgramController
from target.aigp.simulator import AIGPSimulator


class Controller(ProgramController[VelocityNed]):
    targets = ("vq1.r1",)

    def __init__(self):
        super().__init__(Program())


if __name__ == "__main__":
    AIGPSimulator(Controller, "vq1.r1").rollout()
