from dataclasses import replace

from target.aigp.controllers.classical.exp006_contour_clock import Controller as ContourClock


class Controller(ContourClock):
    def __init__(self, trajectory, config, rate_fit, estimate):
        drag = (*config.body_resistance_per_m[:2], .0398)
        super().__init__(trajectory, replace(config, body_resistance_per_m=drag), rate_fit, estimate)
