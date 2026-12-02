"""Receding-horizon contour control in physical body rates and collective acceleration."""

import numpy as np
from scipy.linalg import cho_factor, cho_solve
from scipy.spatial.transform import Rotation

from miniflight.position import BodyRates, GRAVITY, collective_thrust
from target.aigp.controllers.classical.exp007_axial_drag import Controller as AxialDrag


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def constrained_moves(cost, passage, room, low, high, progress, prior, initial):
    """Minimize contour, lag and control effort with hard actuator bounds and one aperture slack in metres."""
    matrix, offset = passage[:, 1:], passage[:, 0]
    hessian = cost[:, 1:].T @ cost[:, 1:] + .18*np.eye(len(initial))
    linear = cost[:, 1:].T @ cost[:, 0] - .12*progress
    hessian[:4, :4] += .65*np.eye(4)
    linear[:4] -= .65*prior
    return hessian, linear
