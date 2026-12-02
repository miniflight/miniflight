import unittest
from miniflight.position import PositionConfig, collective_thrust


class CollectiveTest(unittest.TestCase):
    def test_quadratic_command_from_zero_to_full(self):
        config = PositionConfig(.26, 57., thrust_curve=(0., 72.))
        for throttle in (0., .25, .5, 1.):
            self.assertAlmostEqual(collective_thrust(config, 72.*throttle**2), throttle)
