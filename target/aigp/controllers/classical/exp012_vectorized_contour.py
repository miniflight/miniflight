"""Batched evaluation of the exp010 dynamics and its unchanged constrained optimizer."""

import numpy as np

from miniflight.position import BodyRates, GRAVITY, collective_thrust
from target.aigp.controllers.classical.exp010_predictive_contour import Controller as PredictiveContour, constrained_moves, skew


SKEW_BASIS = np.stack([skew(axis) for axis in np.eye(3)])


class Controller(PredictiveContour):
    pass
