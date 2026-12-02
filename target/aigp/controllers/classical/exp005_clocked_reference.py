"""Classical tracking of a complete position and attitude trajectory."""

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.interpolate import BPoly
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation, Slerp

from miniflight.position import BodyRates, GRAVITY, quadratic_resistance


def command(config, body, up, omega, calibration):
    gain, bias, limit = calibration
    vertical = body.as_matrix()[2, 2]
    if vertical <= 0.:
        raise ValueError("Position control requires an upright vehicle")
    thrust = config.hover_thrust + (up / vertical - GRAVITY) / config.thrust_acceleration
    return BodyRates(*((np.clip(omega, -limit, limit) - bias) / gain), float(np.clip(thrust, 0., 1.)))
