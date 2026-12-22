import unittest
from miniflight.control import BodyRates, motor_control
from miniflight.position import PositionConfig, collective_thrust
from target.aigp import MOTOR_MIX


class CollectiveTest(unittest.TestCase):
    def test_rate_error_reaches_the_motor_outputs(self):
        request = BodyRates(roll_rate=1., thrust=.5)
        command, torque, integral = motor_control(request, (.5, 0, 0), (0, 0, 0), .25,
                                                  kp=(.25,)*3, ki=(.5,)*3, coefficients=MOTOR_MIX)
        self.assertEqual(integral, (.0625, 0, 0))
        self.assertEqual(torque, (.1875, 0, 0))
        self.assertEqual(command.outputs, (.6875, .3125, .6875, .3125))

    def test_quadratic_command_from_zero_to_full(self):
        config = PositionConfig(.26, 57., thrust_curve=(0., 72.))
        for throttle in (0., .25, .5, 1.):
            self.assertAlmostEqual(collective_thrust(config, 72.*throttle**2), throttle)
