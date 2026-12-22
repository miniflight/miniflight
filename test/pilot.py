"""Exercise the same flight program with fresh and restored visual evidence."""

from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import numpy as np

from miniflight import BodyRates, Frame, State
from miniflight.state import ImuSample
from examples.aigp.racing.pilot import OPENING, Pilot, crossing_speed
from examples.aigp.racing.vision import CAMERA_FROM_BODY, K
from target.aigp.controllers import BaseController, ProgramController
from target.aigp.controllers.vq2 import CONFIG, Controller
from target.aigp.experiments.recording import RecordedController, command_data, recording, replay
from target.aigp.native import NativeRaceState
from target.aigp.simulator import AIGPSimulator


def stationary(i):
    t = i / 50
    sample = ImuSample(t, t, (0., 0., -9.81), (0., 0., 0.))
    return State(time=t, dt=.02, received_at=t, acceleration=sample.acceleration, gyro=sample.gyro,
                 imu_samples=(sample,), frame=Frame(i, round(t * 1e9), t, np.empty((0, 0, 3))))


def aperture():
    center = np.array([10., 0., -.7])
    xyz = (OPENING + center) @ CAMERA_FROM_BODY.T
    rays = xyz @ K.T
    return [(rays[:, :2] / rays[:, 2:], (0., xyz, CAMERA_FROM_BODY @ center))]


class PilotTest(unittest.TestCase):
    def test_portable_program_uses_the_supplied_state_without_a_bound_vehicle(self):
        state = stationary(3)
        race = NativeRaceState(True, True, False, 1., 0, -1., 0.)
        for record in (False, True):
            program = Mock()
            program.update.return_value = BodyRates(thrust=.3)
            controller = ProgramController(program)
            if record:
                controller = RecordedController(lambda: ProgramController(program), Mock())()
            self.assertIsNone(controller.step(state, (), (), None))
            program.update.assert_not_called()
            self.assertEqual(controller.step(state, (), (), race), BodyRates(thrust=.3))
            self.assertIs(program.update.call_args.args[0], state)

    def test_only_declared_gates_require_native_credit(self):
        def rollout(controller, credits, record=False):
            client = Mock(connected=True, packets=(), state=stationary(0))
            client.read.return_value = client.state
            race = NativeRaceState(True, True, False, 1., credits, -1., 0.)
            reader = Mock()
            reader.poll.return_value = (race,)
            clock = Mock()
            clock.monotonic.return_value = 0.
            controller.program.update = Mock(side_effect=StopIteration)
            make = lambda: controller
            sim = AIGPSimulator(RecordedController(make, Mock()) if record else make, "vq2.r2",
                                client=client, clock=clock, race_reader=reader, launcher=lambda *a, **kw: nullcontext())
            return sim.rollout()

        for record in (False, True):
            with self.assertRaisesRegex(RuntimeError, "0/1"):
                rollout(Controller(), 0, record)
            with self.assertRaisesRegex(RuntimeError, "1/2"):
                rollout(Controller(gates=2), 1, record)
            self.assertIsNone(rollout(Controller(), 1, record))
            self.assertIsNone(rollout(ProgramController(Mock()), 0, record))

    def test_replay_uses_only_sent_commands(self):
        dropped, sent = BodyRates(thrust=.2), BodyRates(thrust=.3)
        controller = BaseController()
        controller.command_sent = Mock()
        controller.update = Mock(side_effect=[dropped, sent, dropped, sent])
        path = Path(self.enterContext(TemporaryDirectory())) / "flight.jsonl"
        with recording(path) as record:
            wrapper = RecordedController(lambda: controller, record)()
            wrapper.step(None, (), (), None)
            wrapper.step(None, (), (), None)
            record(event="sent", command=command_data(sent))
            wrapper.command_sent(sent)
        controller.command_sent.assert_called_once_with(sent)
        controller.command_sent.reset_mock()
        self.assertEqual(replay(lambda: controller, path), 2)
        controller.command_sent.assert_called_once_with(sent)

    def test_stale_command_never_reaches_the_target_or_program_history(self):
        clock = Mock()
        clock.monotonic.return_value = 0.
        client = Mock(connected=True, packets=(), state=stationary(0))
        client.read.return_value = client.state
        race = NativeRaceState(True, True, False, 0., 0, -1., 0.)
        reader = Mock()
        reader.poll.return_value = (race,)
        program = Mock()

        def slow_update(state):
            clock.monotonic.return_value = .2
            return BodyRates(thrust=.3)

        program.update.side_effect = slow_update
        recorded = RecordedController(lambda: ProgramController(program), Mock())
        sim = AIGPSimulator(recorded, client=client, clock=clock, race_reader=reader,
                            timeout=.1, race_status_timeout=1., launcher=lambda *a, **kw: nullcontext())
        with self.assertRaisesRegex(TimeoutError, "stale IMU"):
            sim.rollout()
        client.send.assert_not_called()
        program.command_sent.assert_not_called()

    def test_uncertainty_cannot_reward_speed(self):
        direction = np.array([1., 0., 0.])
        speeds = [crossing_speed(np.eye(3) * v, direction, 6.) for v in (0., .02, .25, 1., 9.)]
        self.assertTrue(all(a > b > 0 for a, b in zip(speeds, speeds[1:])))

    def test_prior_needs_current_pixels_and_resets_motion(self):
        pilot = Pilot(CONFIG)
        with patch("examples.aigp.racing.pilot.aperture_candidates", return_value=aperture()):
            first = stationary(0)
            self.assertIsNone(pilot.update(first))
            for i in range(1, 4):
                self.assertIsNone(pilot.update(replace(stationary(i), frame=first.frame)))
            self.assertIsNone(pilot.update(stationary(4)))
            command = pilot.update(stationary(5))
            self.assertIsInstance(command, BodyRates)
            self.assertEqual(pilot.history.commands, [])
            pilot.command_sent(command)
            self.assertEqual(len(pilot.history.commands), 1)
            stamp, thrust = pilot.history.commands[0]
            self.assertEqual(stamp, stationary(5).time)
            np.testing.assert_array_equal(thrust, [command.thrust])
        prior = pilot.map_state()
        self.assertEqual(len(prior["gates"]), 1)
        restored = Pilot(CONFIG, prior=prior)
        with patch("examples.aigp.racing.pilot.aperture_candidates", return_value=[]):
            self.assertIsNone(restored.update(stationary(0)))
            self.assertIsNone(restored.update(stationary(1)))
        np.testing.assert_array_equal(restored.history.filter.v, np.zeros(3))
        self.assertEqual(restored.map_state(), prior)
        with patch("examples.aigp.racing.pilot.aperture_candidates", return_value=aperture()):
            self.assertIsInstance(restored.update(stationary(2)), BodyRates)

    def test_adapter_strips_simulator_truth(self):
        state = replace(stationary(0), attitude=object(), motion=object(), motors=object())
        observation = Controller().observations(state)
        self.assertEqual((observation.motion, observation.attitude, observation.motors), (None, None, None))
        self.assertIs(observation.imu_samples, state.imu_samples)
        self.assertIs(observation.frame, state.frame)
