"""Classical tracking of a complete position and attitude trajectory."""

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.interpolate import BPoly
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation, Slerp

from miniflight.position import BodyRates, GRAVITY, quadratic_resistance
