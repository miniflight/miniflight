import json
from pathlib import Path
from struct import unpack
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from miniflight import BodyRates, Ned, Vehicle, run
from target.liftoff.client import SimulatorClient


class VehicleLoopTest(unittest.TestCase):
    def test_an_overrun_waits_one_period_and_an_empty_read_sends_nothing(self):
        class Clock:
            now = 0.

            def monotonic(self):
                return self.now

            def sleep(self, delay):
                self.now += delay

        clock = Clock()
        ticks, sent = [], []

        def receive(now):
            ticks.append(now)
            if len(ticks) == 3:
                raise StopIteration
            return (now,) if len(ticks) == 1 else None

        def update(stamp):
            clock.sleep(.75)
            return stamp

        with self.assertRaises(StopIteration):
            run(receive, update, sent.append, hz=2, clock=clock)
        self.assertEqual(ticks, [0., 1.25, 1.75])
        self.assertEqual(sent, [0.])


class LiftoffClientTest(unittest.TestCase):
    def test_pose_and_command_use_the_vehicle_boundary(self):
        directory = self.enterContext(TemporaryDirectory())
        udp = self.enterContext(patch("target.liftoff.client.socket.socket"))
        pose = Path(directory) / "pose.jsonl"
        vehicle = Vehicle(SimulatorClient(pose, 54321, rate_scale=(7., -7., 6.)))
        vehicle.connect()
        self.addCleanup(vehicle.disconnect)
        self.assertIsNone(vehicle.read(timeout=0))
        row = dict(kind="pose", time=5., position=[1, 2, 3], velocity=[3, 4, 5],
                   angular=[4, 5, 6], forward=[0, 0, 1], right=[1, 0, 0], up=[0, 1, 0])
        pose.write_text(json.dumps(row))
        self.assertIsNone(vehicle.read(timeout=0))
        with pose.open("a") as stream:
            stream.write("\n")
        state = vehicle.read(timeout=0)
        self.assertEqual(state.motion.position, Ned(3, 1, -2))
        self.assertEqual(state.motion.velocity, Ned(5, 3, -4))
        self.assertEqual(state.attitude.angular_velocity, (-6, -4, 5))
        self.assertEqual(state.motion.time, 5.)
        self.assertIsNone(state.time)  # This feed has no IMU clock.
        self.assertIsNone(vehicle.read(timeout=0))
        vehicle.arm()
        vehicle.send(BodyRates(1.75, 1.75, 1.5, .75))
        vehicle.disarm()
        messages = [unpack("<BHBffffB", args[0]) for args, _ in udp.return_value.send.call_args_list]
        self.assertEqual(messages, [(0x4D, 0, 2, 0., 0., 0., -1., 0),
                                    (0x4D, 1, 1, .25, -.25, .25, .5, 1),
                                    (0x4D, 2, 3, 0., 0., 0., -1., 0)])
