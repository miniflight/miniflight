import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from miniflight import Attitude, Motion, MotorControls, Ned, State, VelocityNed
from target.aigp.client import Gate, Packet, TrackInfo
from examples.aigp.controllers import BaseController, load_controller
from target.aigp.native import NativeRaceState


class ControllerSelectionTest(unittest.TestCase):
    def test_external_controller(self):
        module = SimpleNamespace(Controller=BaseController)
        with patch.dict(sys.modules, {"research.pilot": module}):
            self.assertIs(load_controller("research.pilot"), BaseController)

    def test_motor_tick_without_a_bound_vehicle(self):
        gate = Gate(0, Ned(5, 0, -1), (1, 0, 0, 0), 2, 2)
        track = Packet(SimpleNamespace(get_type=lambda: "ENCAPSULATED_DATA"), 0., TrackInfo(1, (gate,)))
        race = NativeRaceState(True, True, False, 1., 0, -1., 1., (gate.position,))
        state = State(time=1., received_at=1., gyro=(0., 0., 0.),
                      motion=Motion(1., 1., Ned(0, 0, 0), Ned(0, 0, 0)), attitude=Attitude(1., 1., 0., 0., 0.))
        controller = load_controller("r1_motors")()
        self.assertIsNone(controller.step(None, (track,), (), None))
        command = controller.step(state, (), (), race)
        self.assertIsInstance(command, MotorControls)
        self.assertEqual(len(command.outputs), 4)
        self.assertEqual(controller.gyro, state.gyro)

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
