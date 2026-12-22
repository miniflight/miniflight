from miniflight import BodyRates
from examples.aigp.controllers import BaseController


class Controller(BaseController):
    def step(self, state, telemetry, frames, race_state) -> BodyRates:
        return BodyRates()
