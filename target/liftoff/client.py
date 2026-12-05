"""Read Unity pose samples and send commands through Liftoff's stick bridge."""

from math import asin, atan2, isfinite
from pathlib import Path
import socket
from struct import Struct
from time import monotonic, sleep

from miniflight import Attitude, BodyRates, Motion, Ned, State
from miniflight.diagnostics import JsonLines
from target import BaseTarget


_PACKET = Struct("<BHBffffB")
_STICKS, _ARM, _DISARM = 1, 2, 3


def unity_to_ned(vector):
    x, y, z = vector
    return Ned(z, x, -y)


def _state(row, received_at):
    stamp = row["time"]
    forward, right, up = row["forward"], row["right"], row["up"]
    # Unity is left-handed. Angular velocity changes sign with handedness.
    rates = tuple(sign * sum(rate * component for rate, component in zip(row["angular"], axis, strict=True))
                  for sign, axis in ((-1, forward), (-1, right), (1, up)))
    roll = atan2(-right[1], up[1])
    pitch = asin(max(-1., min(1., forward[1])))
    yaw = atan2(forward[0], forward[2])
    motion = Motion(stamp, received_at, unity_to_ned(row["position"]), unity_to_ned(row["velocity"]))
    return State(motion=motion, attitude=Attitude(stamp, received_at, roll, pitch, yaw, rates))


class SimulatorClient(BaseTarget):
    commands = frozenset((BodyRates,))

    def __init__(self, pose_file, control_port, *, rate_scale):
        """Use signed FRD rates in rad/s per unit stick for the selected airframe."""
        self.pose_file = Path(pose_file)
        self.control_port = control_port
        self.rate_scale = tuple(rate_scale)
        if len(self.rate_scale) != 3 or any(not isfinite(rate) or rate == 0. for rate in self.rate_scale):
            raise ValueError("Liftoff requires three nonzero finite stick rate scales")
        self._socket = None

    def connect(self):
        if self._socket is not None:
            raise RuntimeError("Liftoff is already connected")
        self._sequence = 0
        self._armed = False
        self.state = None
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            udp.connect(("127.0.0.1", self.control_port))
        except BaseException:
            udp.close()
            raise
        self._socket = udp
        self._poses = JsonLines(self.pose_file)

    def disconnect(self):
        if self._socket is not None:
            try:
                self._socket.close()
            finally:
                self._socket = None
                self._poses.close()

    def read(self, timeout=1.0):
        if self._socket is None:
            raise RuntimeError("Liftoff is not connected")
        deadline = monotonic() + timeout
        previous = self.state.motion.time if self.state else -float("inf")
        while True:
            poses = (p for p in self._poses.poll() if p.get("kind") == "pose" and p["time"] > previous)
            if (row := max(poses, key=lambda p: p["time"], default=None)) is not None:
                self.state = _state(row, monotonic())
                return self.state
            remaining = deadline - monotonic()
            if remaining <= 0.:
                return None
            sleep(min(.005, remaining))

    def _send(self, command, roll=0., pitch=0., yaw=0., throttle=-1.):
        if self._socket is None:
            raise RuntimeError("Liftoff is not connected")
        self._socket.send(_PACKET.pack(0x4D, self._sequence, command, roll, pitch, yaw, throttle, self._armed))
        self._sequence = (self._sequence + 1) & 0xFFFF

    def send(self, command):
        if not isinstance(command, BodyRates):
            raise TypeError("Liftoff expects BodyRates")
        rates = command.roll_rate, command.pitch_rate, command.yaw_rate
        sticks = tuple(max(-1., min(1., rate / scale)) for rate, scale in zip(rates, self.rate_scale, strict=True))
        self._send(_STICKS, *sticks, 2. * command.thrust - 1.)

    def arm(self):
        self._send(_ARM)
        self._armed = True

    def disarm(self):
        self._armed = False
        self._send(_DISARM)
