"""Batched evaluation of the exp010 dynamics and its unchanged constrained optimizer."""

import numpy as np

from miniflight.position import BodyRates, GRAVITY, collective_thrust
from target.aigp.controllers.classical.exp010_predictive_contour import Controller as PredictiveContour, constrained_moves, skew


SKEW_BASIS = np.stack([skew(axis) for axis in np.eye(3)])


class Controller(PredictiveContour):
    def horizon(self, position, velocity, attitude, gyro, baseline):
        self.horizon_slack = self.predicted_crossings = None
        gates = np.flatnonzero(self.crossing_times > self.phase + 1.e-5)[:2]
        if not len(gates):
            return None
        return super().horizon(position, velocity, attitude, gyro, baseline)
