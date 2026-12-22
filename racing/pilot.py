"""A single camera/IMU feedback loop for an empty or carried gate map."""

from collections import deque
from math import atan2, hypot

import numpy as np
from scipy.spatial.transform import Rotation

from miniflight import BodyRates, State
from miniflight.attitude import stationary_rotation
from miniflight.position import quadratic_resistance, track_velocity
from racing.gate_filter import GateFilter, GateHistory
from racing.gate_path import GateCurve, SpeedReference, unit
from racing.vision import CAMERA_FROM_BODY, K, aperture_candidates, best_pose, refine


OPENING = .75 * np.array([[0, -1, -1], [0, 1, -1], [0, 1, 1], [0, -1, 1]])


def crossing_speed(covariance, direction, maximum):
    """Minimize travel time plus expected loss from tracking error.

    Approximate the loss by squared cross-track error in units of usable
    clearance. The timing and retry costs are provisional, not calibrated odds.
    """
    transverse = np.eye(3) - np.outer(direction, direction)
    variance = max(0., np.linalg.eigvalsh(transverse @ covariance @ transverse)[-1])
    # A nominal 10 m leg, 5 s restart, 0.55 m margin and 65 ms tracking error.
    # Minimize 10/v + 5 * (v / .55)**2 * (.065**2 + variance / maximum**2).
    optimum = (.55**2 / (.065**2 + variance / maximum**2)) ** (1 / 3)
    return min(maximum, float(optimum))


class Pilot:
    """The stationary launch grid defines a local frame. Each run gets fresh motion."""

    def __init__(self, config, *, prior=None, gates=1, track=track_velocity):
        if type(gates) is not int or gates < 1:
            raise ValueError("request at least one gate")
        self.config = config
        self.track = track
        if prior is not None:
            keys = [gate["id"] for gate in prior["gates"]]
            if keys != list(range(1, len(keys) + 1)):
                raise ValueError("expected a map in observed route order starting at gate 1")
        self.prior = prior
        self.goal = gates
        self.index = 1
        self.history = None
        self.frame = None
        self.samples = deque(maxlen=3)
        self.candidate = None
        self.heading = 0.
        self.speed = SpeedReference()
        self.started = None
        self.sequence = 0

    def _initialize(self, state):
        if abs(hypot(*state.acceleration) - 9.81) > .5 or hypot(*state.gyro) > .05:
            return
        rotation = stationary_rotation(state.acceleration).as_rotation_matrix()
        f = GateFilter(rotation, np.zeros(3), self.config.thrust_curve,
                       self.config.body_resistance_per_m, CAMERA_FROM_BODY, K)
        f.attitude_corrections = False
        f.image_time_sigma = .01
        if self.prior is not None:
            f.restore_map(self.prior)
        self.history = GateHistory(f, state.time, state.gyro, seconds=.25)

    def _apertures(self, image, key):
        # Overlapping gates can form one contour. A map can seed the edge
        # search, but all four edges must still have independent pixel support.
        f = self.history.filter
        if key in f.gates and (projection := f.measurement(key, OPENING)) is not None:
            corners = refine(image, projection[0], minimum_supported=4, red_edges=True)
            pose = best_pose(corners)
            if pose is not None and pose[0] <= 1.5:
                yield corners, pose
        yield from aperture_candidates(image, close_gaps=True, with_pose=True)

    def _observe(self, state):
        frame = state.frame
        if frame is None or self.frame == (frame.id, frame.time_ns):
            return
        self.frame = (frame.id, frame.time_ns)
        age = state.received_at - frame.received_at
        if abs(age) > .1:
            return
        stamp = state.time - max(0., age)
        f = self.history.filter
        # Once the opening fills the image, a smaller complete aperture can
        # already constrain the next leg while we finish the current crossing.
        key = self.index
        if key < self.goal and key in f.gates and np.linalg.norm(f.gates[key][1] - f.p) < 1.8:
            key += 1
        for corners, (error, xyz, center) in self._apertures(frame.bgr, key):
            if error > 2.5:
                continue
            position = f.p + f.R @ f.C.T @ center
            if key in f.gates:
                predicted = f.gates[key][1]
                if np.linalg.norm(predicted - position) > max(1.5, .25 * center[2]):
                    continue
            else:
                if center[2] < 2.5:
                    continue
                if self.candidate != key or (self.samples and np.linalg.norm(self.samples[-1] - position) > max(.4, .08 * center[2])):
                    self.candidate = key
                    self.samples.clear()
                self.samples.append(position)
                if len(self.samples) < self.samples.maxlen:
                    return
            self.sequence += 1
            self.history.observe(dict(id=self.sequence, image_id=frame.id, key=key,
                                      time=stamp, pixels=corners, points=OPENING,
                                      seed=(center, (xyz[1] - xyz[0]) / 1.5),
                                      sigma_px=max(1., error * 1.5)))
            return

    def update(self, state: State) -> BodyRates | None:
        if state.time is None or state.received_at is None or state.gyro is None or state.acceleration is None:
            return None
        if self.history is None:
            self._initialize(state)
            if self.history is None:
                return None
        for sample in state.imu_samples:
            self.history.imu(sample.time, sample.gyro, sample.acceleration)
        self._observe(state)
        f = self.history.filter
        if self.started is None:
            if self.index not in f.last_visual:
                return None
            self.started = state.time
        if state.time - self.started > 15 * self.goal:
            raise TimeoutError("aperture approach timed out")

        bend = np.zeros(3)
        while self.index in f.gates:
            relative, covariance, _, _ = f.relative(self.index)
            center = f.gates[self.index][1]
            previous = f.gates[self.index - 1][1] if self.index > 1 else np.zeros(3)
            chord = unit((center - previous) * [1., 1., 0.])
            distance = chord @ relative
            if distance < -.8:
                self.index += 1
                if self.index > self.goal:
                    raise StopIteration
                continue
            # Fit the same local path through any available neighbours. No
            # change of pilot when a future gate becomes observable.
            before = f.gates[self.index - 2][1] if self.index > 2 else np.zeros(3)
            after = f.gates.get(self.index + 1)
            entry = unit(chord + unit((previous - before) * [1., 1., 0.]))
            exit_dir = unit(chord + unit((after[1] - center) * [1., 1., 0.])) if after else chord
            start = previous - center
            if self.index == 1:
                start[2] = 0.  # climb onto the line from rest
            curve = GateCurve(start, entry, exit_dir)
            point, tangent, curvature, _ = curve.geometry(curve.closest(-relative))
            target = crossing_speed(covariance, tangent, self.config.max_speed)
            speed, _ = self.speed.update(target, state.dt)
            error = relative + point
            velocity = speed * tangent + self.config.position_gain * (error - tangent * (error @ tangent))
            bend = curvature * speed**2
            self.heading = atan2(tangent[1], tangent[0])
            break
        else:
            # Hold the last bearing while looking for the next aperture.
            speed, _ = self.speed.update(0., state.dt)
            velocity = speed * np.array([np.cos(self.heading), np.sin(self.heading), 0.])
        if state.time - max(f.last_visual.values(), default=self.started) > 2.5:
            raise TimeoutError(f"lost visual support approaching gate {self.index}")
        drag = f.R @ quadratic_resistance(f.R.T @ f.v, self.config.body_resistance_per_m)
        attitude = Rotation.from_matrix(f.R).as_euler('xyz')
        return self.track(self.config, f.v, attitude, velocity, self.heading, bend + drag - f.ba)

    def command_sent(self, command: BodyRates) -> None:
        self.history.command(self.history.time, [command.thrust])

    def map_state(self):
        if self.history is None or not self.history.filter.last_visual:
            return self.prior
        return self.history.filter.map_state()
