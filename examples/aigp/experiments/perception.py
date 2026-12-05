"""Camera observation costs for classical trajectory planning."""

import numpy as np


def fov_visibility(rays, half_fov, near, sharpness=10.):
    angles = np.arctan2(np.abs(rays[..., :2]), rays[..., 2:3])
    margins = np.concatenate((half_fov - angles, rays[..., 2:3] - near), axis=-1)
    return (.5 + .5*np.tanh(sharpness*margins)).prod(axis=-1)
