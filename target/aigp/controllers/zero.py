from miniflight import BodyRates
from target.aigp.controllers import BaseController


class Controller(BaseController):
    def update(self, telemetry, frames, race_state) -> BodyRates:
        return BodyRates()
