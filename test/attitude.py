"""The scalar attitude path must work without the simulator dependencies."""

from pathlib import Path
import subprocess
import sys
import unittest

from common.math import Quaternion


class AttitudeTest(unittest.TestCase):
    def test_gyro_without_site_packages(self):
        script = """
import math, sys
from miniflight.estimate import GyroAttitude, stationary_rotation
from miniflight.signals import RateSample

rotation = stationary_rotation((0, 0, -9.81))
observer = GyroAttitude(rotation, RateSample(0, 0, (0, 0, 1)))
result = observer.update(RateSample(.5, .5, (0, 0, 3)))
assert math.dist(result.to_euler(), (0, 0, 1)) < 1e-12
assert math.isclose(math.hypot(*result.q), 1.)
assert "numpy" not in sys.modules
"""
        subprocess.run([sys.executable, "-E", "-B", "-S", "-c", script],
                       cwd=Path(__file__).resolve().parents[1], check=True)

    def test_zero_rotations_fail_explicitly(self):
        with self.assertRaises(ValueError):
            Quaternion(0, 0, 0, 0).normalize()
        with self.assertRaises(ValueError):
            Quaternion.from_axis_angle((0, 0, 0), 1.)
