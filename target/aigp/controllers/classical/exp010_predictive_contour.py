"""Receding-horizon contour control in physical body rates and collective acceleration."""

import numpy as np
from scipy.linalg import cho_factor, cho_solve
from scipy.spatial.transform import Rotation

from miniflight.position import BodyRates, GRAVITY, collective_thrust
from target.aigp.controllers.classical.exp007_axial_drag import Controller as AxialDrag
