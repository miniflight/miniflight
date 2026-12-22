"""Classical tracking of a complete position and attitude trajectory."""

from collections.abc import Mapping
from contextlib import nullcontext

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.interpolate import BPoly
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation, Slerp

from miniflight import BodyRates
from miniflight.position import GRAVITY, collective_thrust, quadratic_resistance
from examples.aigp.controllers import BaseController


def open_plan(source):
    return nullcontext(source) if isinstance(source, Mapping) else np.load(source, allow_pickle=False)


def command(config, acceleration, velocity, attitude, nominal, rate, calibration):
    body = Rotation.from_euler("xyz", attitude)
    drag = body.apply(quadratic_resistance(body.inv().apply(velocity), config.body_resistance_per_m))
    up = max(0., GRAVITY - np.clip(acceleration[2], -config.max_acceleration, config.max_acceleration) - drag[2])
    horizontal = acceleration[:2] + drag[:2]
    bound = min(config.max_horizontal_acceleration or config.max_acceleration, up * np.tan(config.max_tilt))
    horizontal *= min(1., bound / max(1.e-9, np.linalg.norm(horizontal)))
    down = np.r_[-horizontal, up]
    original = nominal.as_matrix()[:, 2]
    norm = np.linalg.norm(down)
    down = down / norm if norm > 0. else original
    axis = np.cross(original, down)
    size = np.linalg.norm(axis)
    target = Rotation.from_rotvec(axis * np.arctan2(size, original @ down) / max(1.e-12, size)) * nominal
    error = body.inv() * target
    omega = config.attitude_gain * error.as_rotvec() + error.apply(rate)
    gain, bias, limit = calibration
    vertical = body.as_matrix()[2, 2]
    if vertical <= 0.:
        raise ValueError("Position control requires an upright vehicle")
    thrust = collective_thrust(config, up / vertical)
    return BodyRates(*((np.clip(omega, -limit, limit) - bias) / gain), thrust)


class Controller(BaseController):
    """Follow one course using a caller-supplied clocked pose in local NED."""

    def __init__(self, trajectory, config, rate_fit, estimate):
        with open_plan(trajectory) as data:
            self.times = data["launch_time_s"]
            states = data["launch_states"]
            self.crossing_times = self.times[data["launch_gate_indexes"]]
            self.pose_times = data["launch_pose_time_s"]
            self.orientation = Slerp(self.pose_times, Rotation.from_quat(data["launch_pose_quat"]))
            self.rates = data["launch_pose_rate"]
        self.curve = BPoly.from_derivatives(self.times, states.tolist())
        self.distance = cumulative_trapezoid(np.linalg.norm(states[:, 1], axis=1), self.times, initial=0.)
        self.finish = float(min(self.times[-1], self.pose_times[-1]))
        self.calibration = tuple(np.array([row[key] for row in rate_fit])
                                 for key in ("gain", "bias_rad_s", "limit_rad_s"))
        self.config, self.estimate = config, estimate
        self.last_stamp = None
        self.phase = 0.

    def reference(self, phase, derivative):
        offset = self.registration(phase, derivative) if phase < self.crossing_times[0] else 0.
        return self.curve(phase, derivative) + offset

    def project(self, position, interval):
        lo = self.phase
        station = np.interp(lo, self.times, self.distance)
        hi = min(self.finish, np.interp(station + self.config.max_speed * interval, self.distance, self.times))
        if hi - lo <= 1.e-6:
            return lo

        def squared_error(time):
            error = self.reference(time, 0) - position
            return error @ error

        phase = minimize_scalar(squared_error, bounds=(lo, hi), method="bounded",
                                options={"xatol": 1.e-4}).x
        return min((lo, phase, hi), key=squared_error)

    def phase_and_lag(self, stamp, position):
        return min(self.finish, stamp - self.start_stamp), 0.

    def tracking_acceleration(self, acceleration, position_error, velocity_error, schedule_error):
        return acceleration + self.config.velocity_gain * (velocity_error + self.config.position_gain * (position_error + schedule_error))

    def step(self, state, telemetry, frames, race_state) -> BodyRates | None:
        if race_state is None or not race_state.started:
            return None
        if race_state.completed:
            return BodyRates(0., 0., 0., 0.)
        measurement = self.estimate()
        if measurement is None:
            return None
        stamp, position, velocity, attitude = measurement
        position, velocity = np.asarray(position), np.asarray(velocity)
        if self.last_stamp is None:
            self.last_stamp = stamp
            self.start_stamp = stamp
            self.registration = BPoly.from_derivatives(
                [0., float(self.crossing_times[0])],
                [[position - self.curve(0.), velocity - self.curve(0., 1), np.zeros(3)], np.zeros((3, 3))])
        stamp = max(stamp, self.last_stamp)
        self.phase, lag = self.phase_and_lag(stamp, position)
        phase = self.phase
        self.last_stamp = stamp
        point, target_velocity, acceleration = (self.reference(phase, i) for i in range(3))
        request = self.tracking_acceleration(acceleration, point - position, target_velocity - velocity, lag * target_velocity)
        nominal = self.orientation(phase)
        feedforward = np.array([np.interp(phase, self.pose_times, rate) for rate in self.rates.T])
        # The observer uses this index to associate images. Flight follows phase.
        self.gate_cursor = min(int(np.searchsorted(self.crossing_times, phase)), len(self.crossing_times) - 1)
        self.target = point, target_velocity, request
        return command(self.config, request, velocity, attitude, nominal, feedforward, self.calibration)
