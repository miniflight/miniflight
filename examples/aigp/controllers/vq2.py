"""VQ2 R2 from the stationary grid. Only camera and IMU reach the pilot."""

from dataclasses import replace

from miniflight.position import PositionConfig, track_velocity
from examples.aigp.racing.pilot import Pilot
from examples.aigp.controllers import ProgramController


# VQ2 sub-20 checkpoint, local linearization of collective about hover.
HOVER = .2648080012437167
SLOPE = 57.891
CONFIG = PositionConfig(hover_thrust=HOVER, thrust_acceleration=SLOPE,
                        thrust_curve=(2 * 9.81 / HOVER - SLOPE, (SLOPE - 9.81 / HOVER) / HOVER),
                        body_resistance_per_m=(.044, .043, 0.), max_speed=6.,
                        position_gain=1.8, velocity_gain=3., attitude_gain=8.,
                        max_acceleration=4., max_tilt=.6, max_rate=3.)


class Controller(ProgramController):
    targets = ("vq2.r2",)

    def __init__(self, *, prior=None, gates=1, track=track_velocity):
        super().__init__(Pilot(CONFIG, prior=prior, gates=gates, track=track))
        self.required_gates = gates

    def observations(self, state):
        return replace(state, motion=None, attitude=None, motors=None)
