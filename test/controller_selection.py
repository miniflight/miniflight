import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from miniflight import Motion, Ned, State, VelocityNed
from target.aigp.controllers import BaseController, load_controller


class ControllerSelectionTest(unittest.TestCase):
    def test_external_controller(self):
        module = SimpleNamespace(Controller=BaseController)
        with patch.dict(sys.modules, {"research.pilot": module}):
            self.assertIs(load_controller("research.pilot"), BaseController)

    def test_velocity_example_climbs_then_moves_north(self):
        program = load_controller("examples.aigp.velocity_ned")().program

        def sample(t, down):
            motion = Motion(t, t, Ned(0, 0, down), Ned(0, 0, 0))
            return State(time=t, received_at=t, gyro=(0, 0, 0), motion=motion)

        self.assertEqual(program.update(sample(0, 0)), VelocityNed(0, 0, -1))
        self.assertEqual(program.update(sample(1, -1)), VelocityNed(1, 0, 0))
        self.assertEqual(program.update(sample(3, -1)), VelocityNed(0, 0, 0))
        with self.assertRaises(StopIteration):
            program.update(sample(4, -1))
