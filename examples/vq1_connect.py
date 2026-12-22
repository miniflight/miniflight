"""Print one native position packet from an already-running simulator."""
from examples.aigp.controllers import BaseController
from target.aigp.client import SimulatorClient
from examples.aigp.simulator import AIGPSimulator


class Observe(BaseController):
    def step(self, state, telemetry, frames, race_state):
        for packet in telemetry:
            if packet.data.get_type() == "LOCAL_POSITION_NED":
                print(packet.data)
                raise StopIteration
        return None


if __name__ == "__main__":
    AIGPSimulator(Observe, client=SimulatorClient(camera_port=None)).rollout(attach=True)
