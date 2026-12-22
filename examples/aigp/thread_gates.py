"""Run the R1 position baseline using the simulator's published course."""

from examples.aigp.simulator import AIGPSimulator
from examples.aigp.controllers.r1_gates import Controller


if __name__ == "__main__":
    AIGPSimulator(Controller, "vq1.r1").rollout()
