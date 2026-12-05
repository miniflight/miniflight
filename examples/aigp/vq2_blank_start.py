"""Survey the first VQ2.R2 aperture from a stationary grid."""

from collections import deque
from math import hypot

import numpy as np

from miniflight import Ned, vehicle
from miniflight.attitude import stationary_rotation
from target.aigp.controllers import BaseController
from .experiments.camera_imu.vision import CAMERA_FROM_BODY, aperture_candidates


class Controller(BaseController):
    targets = ("vq2.r2",)

    def __init__(self, gates=None):
        self.gates = {} if gates is None else gates
        self.centers = deque(maxlen=3)

    def update(self, telemetry, frames, race_state):
        if race_state is None or not race_state.started or race_state.active_gate_index != 0:
            return None
        state = vehicle.state
        if state.acceleration is None or state.gyro is None:
            return None
        if abs(hypot(*state.acceleration) - 9.81) > .5 or hypot(*state.gyro) > .05:
            self.centers.clear()
            return None
        camera_to_grid = stationary_rotation(state.acceleration).as_rotation_matrix() @ CAMERA_FROM_BODY.T
        for frame in frames:
            if abs(frame.received_at - state.received_at) > .1:
                continue
            _, pose = next(aperture_candidates(frame.bgr, close_gaps=True, with_pose=True), (None, None))
            if pose is not None and pose[0] <= 2.:
                self.centers.append(camera_to_grid @ pose[2])
        if len(self.centers) < self.centers.maxlen:
            return None
        centers = np.asarray(self.centers)
        center = np.median(centers, axis=0)
        if np.max(np.linalg.norm(centers - center, axis=1)) > .25:
            return None
        self.gates[1] = Ned(*map(float, center))
        print(f"gate 1: {self.gates[1]} (m from launch grid)", flush=True)
        raise StopIteration
