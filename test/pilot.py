"""Exercise the same flight program with fresh and restored visual evidence."""

from dataclasses import replace
import unittest
from unittest.mock import patch

import numpy as np

from miniflight import BodyRates, Frame, State
from miniflight.state import ImuSample
from racing.pilot import OPENING, Pilot, crossing_speed
from racing.vision import CAMERA_FROM_BODY, K
from target.aigp.controllers.vq2 import CONFIG, Controller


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
    def test_uncertainty_cannot_reward_speed(self):
        direction = np.array([1., 0., 0.])
        speeds = [crossing_speed(np.eye(3) * v, direction, 6.) for v in (0., .02, .25, 1., 9.)]
        self.assertTrue(all(a > b > 0 for a, b in zip(speeds, speeds[1:])))

    def test_prior_needs_current_pixels_and_resets_motion(self):
        pilot = Pilot(CONFIG)
        with patch("racing.pilot.aperture_candidates", return_value=aperture()):
            first = stationary(0)
            self.assertIsNone(pilot.update(first))
            for i in range(1, 4):
                self.assertIsNone(pilot.update(replace(stationary(i), frame=first.frame)))
            self.assertIsNone(pilot.update(stationary(4)))
            self.assertIsInstance(pilot.update(stationary(5)), BodyRates)
        prior = pilot.map_state()
        self.assertEqual(len(prior["gates"]), 1)
        restored = Pilot(CONFIG, prior=prior)
        with patch("racing.pilot.aperture_candidates", return_value=[]):
            self.assertIsNone(restored.update(stationary(0)))
            self.assertIsNone(restored.update(stationary(1)))
        np.testing.assert_array_equal(restored.history.filter.v, np.zeros(3))
        self.assertEqual(restored.map_state(), prior)
        with patch("racing.pilot.aperture_candidates", return_value=aperture()):
            self.assertIsInstance(restored.update(stationary(2)), BodyRates)

    def test_adapter_strips_simulator_truth(self):
        state = replace(stationary(0), attitude=object(), motion=object(), motors=object())
        observation = Controller().observations(state)
        self.assertEqual((observation.motion, observation.attitude, observation.motors), (None, None, None))
        self.assertIs(observation.imu_samples, state.imu_samples)
        self.assertIs(observation.frame, state.frame)
