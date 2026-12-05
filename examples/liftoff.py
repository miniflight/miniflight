"""Fly one Field Day lap from Liftoff's published gate poses and vehicle pose."""

import argparse
from contextlib import closing
from dataclasses import replace
from math import cos
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic

import numpy as np
from scipy.interpolate import CubicHermiteSpline
from scipy.spatial.transform import Rotation

from miniflight import BodyRates, Vehicle, run
from miniflight.diagnostics import JsonLines
from miniflight.position import PositionConfig, acceleration_control, position_control, trajectory_acceleration
from target.liftoff.client import SimulatorClient, unity_to_ned
from target.liftoff.native import RUNTIME, launch


MENU = ("SINGLE PLAYER", "RACE", "RACE Show everyone what you got! Pick a race and shatter the record time.",
        "STRAW BALE", "FIELD DAY", "SELECT")
STICK_RATES = (7., -7., 6.)  # signed rad/s per unit stick for the default Field Day quad
DRAG = np.array([.02495, .02495, .3373])
HOVER = PositionConfig(.31, 32., position_gain=1.2, velocity_gain=1.8, attitude_gain=5.,
                       max_speed=7.9, max_acceleration=3.5, max_tilt=.33, max_rate=2.)
RACE = replace(HOVER, thrust_curve=(9.2358, 43.4829), max_acceleration=5., max_tilt=.55, max_rate=2.6)


class RacingLine:
    """Fit a curve through each gate along its normal and limit speed through the bends."""

    def __init__(self, start, centers, normals):
        starts = np.vstack((start, centers[:-1]))
        chords = centers - starts
        normals = normals * np.where(np.sum(normals * chords, axis=1) < 0., -1., 1.)[:, None]
        midpoints = .5 * (starts + centers) - (0., 0., .8)
        points = np.vstack((start, np.stack((midpoints, centers), axis=1).reshape(-1, 3), centers[-1] + 2.5 * normals[-1]))
        knots = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
        tangent = np.gradient(points, knots, axis=0)
        tangent[2:-1:2] = normals
        tangent[-1] = normals[-1]
        shape = CubicHermiteSpline(knots, points, tangent)
        grid = np.unique(np.r_[np.linspace(0., knots[-1], int(knots[-1] / .33) + 2), knots[2:-1:2]])
        self.points, derivative, second = shape(grid), shape(grid, 1), shape(grid, 2)
        length = np.linalg.norm(derivative, axis=1)
        direction = derivative / length[:, None]
        curvature = np.linalg.norm(np.cross(derivative, second), axis=1) / length**3
        yaw_per_metre = abs(derivative[:, 0] * second[:, 1] - derivative[:, 1] * second[:, 0]) / np.maximum(
            1.e-6, np.sum(derivative[:, :2]**2, axis=1) * length)
        distance = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        # Bound corner acceleration, climb rate and heading rate along the line.
        speed_squared = np.minimum(RACE.max_speed**2, 1.8 / np.maximum(1.e-6, curvature))
        speed_squared = np.minimum(speed_squared, (3.5 / np.maximum(.001, abs(direction[:, 2])))**2)
        speed_squared = np.minimum(speed_squared, (1.3 / np.maximum(.001, yaw_per_metre))**2)
        speed_squared[0] = .04
        for i, step in enumerate(distance):
            speed_squared[i + 1] = min(speed_squared[i + 1], speed_squared[i] + 2. * 2.2 * step)
        for i in reversed(range(len(distance))):
            speed_squared[i] = min(speed_squared[i], speed_squared[i + 1] + 2. * 1.9 * distance[i])
        speed = np.sqrt(speed_squared)
        self.time = np.r_[0., np.cumsum(2. * distance / (speed[1:] + speed[:-1]))]
        self.curve = CubicHermiteSpline(self.time, self.points, speed[:, None] * direction)
        self.cursor = 0

    def reference(self, position):
        while self.cursor + 1 < len(self.points):
            current, ahead = self.points[self.cursor:self.cursor + 2]
            if np.linalg.norm(position - current) <= np.linalg.norm(position - ahead):
                break
            self.cursor += 1
        here = self.time[self.cursor]
        look = min(self.time[-1], here + .10)
        target = self.curve(here)
        view = self.curve(min(self.time[-1], look + .65)) - target
        return (target, self.curve(look, 1), self.curve(look, 2)), np.arctan2(view[1], view[0])


class Controller:
    """Track the known course from the vehicle's measured motion and attitude."""

    def __init__(self, start, centers, normals, rate_limits):
        self.hover = np.asarray(start) - (0., 0., .9)
        self.line = RacingLine(self.hover, centers, normals)
        self.rate_limits = rate_limits
        self.lifting = True
        self.bias, self.time = 0., None
        self.integral = (0., 0., 0.)

    def update(self, state):
        position, velocity = np.asarray(state.motion.position), np.asarray(state.motion.velocity)
        attitude = state.attitude.roll, state.attitude.pitch, state.attitude.yaw
        if cos(attitude[0]) * cos(attitude[1]) < .55:
            raise RuntimeError("Lost upright attitude")
        stamp = state.motion.time
        dt = 0. if self.time is None else np.clip(stamp - self.time, 0., .06)
        self.time = stamp
        self.lifting = self.lifting and np.linalg.norm(position - self.hover) >= .4
        if self.lifting:
            self.bias = np.clip(self.bias + dt * .035 * np.clip(position[2] - self.hover[2], -.8, .8), -.17, .20)
            command = position_control(replace(HOVER, hover_thrust=HOVER.hover_thrust + self.bias),
                                       position, velocity, attitude, self.hover, attitude[2])
        else:
            reference, yaw = self.line.reference(position)
            acceleration, self.integral = trajectory_acceleration(position, velocity, reference, self.integral, dt,
                kp=1.25, ki=.14, kd=1.85, integral_limit=.6)
            horizontal_speed = np.linalg.norm(velocity[:2])
            demand = acceleration + DRAG * velocity * (horizontal_speed, horizontal_speed, abs(velocity[2]))
            demand = Rotation.from_euler("z", yaw - attitude[2]).apply(demand)
            command = acceleration_control(RACE, demand, attitude, yaw)
        rates = np.clip((command.roll_rate, command.pitch_rate, command.yaw_rate), -self.rate_limits, self.rate_limits)
        return BodyRates(*rates, min(command.thrust, .66))


def fly(runtime):
    with TemporaryDirectory(prefix="miniflight-liftoff-") as directory, \
         launch(runtime, run_dir=directory, menu=MENU) as session, \
         closing(JsonLines(session.race_status_path)) as scores:
        vehicle = Vehicle(SimulatorClient(session.pose_file, session.control_port, rate_scale=STICK_RATES))
        controller = gates = None
        status, gate = {}, 0
        deadline, last_arm = monotonic() + 50., -float("inf")

        def receive(now):
            nonlocal controller, gates, status, gate, deadline, last_arm
            for row in scores.poll():
                if "gates" in row:
                    gates = row["gates"]
                    continue
                status = row
                if not status["valid"] or status["collisions"]:
                    raise RuntimeError(f"Field Day failed at {gate} gates: {status}")
                if gates and status["active_gate_index"] != gate:
                    gate = status["active_gate_index"]
                    print(f"{gate}/{len(gates)} gates in {status['time_seconds']:.2f}s", flush=True)
                    if gate == len(gates):
                        raise StopIteration
            if session.process.poll() is not None or now >= deadline:
                raise RuntimeError(f"Liftoff stopped before the lap finished: {status}")
            state = vehicle.read(timeout=0)
            if state is None or not gates:
                return None
            if not status.get("armed") and now - last_arm >= 1.:
                vehicle.arm()
                last_arm = now
            if not (status.get("armed") and status.get("started")):
                vehicle.send(BodyRates())
                return None
            if controller is None:
                centers = np.array([unity_to_ned(g["center"]) for g in gates])
                normals = np.array([unity_to_ned(g["normal"]) for g in gates])
                controller = Controller(state.motion.position, centers, normals, .3 * np.abs(STICK_RATES))
                deadline = now + 150.
            return (state,)

        vehicle.connect()
        try:
            run(receive, lambda state: controller.update(state), vehicle.send)
        except StopIteration:
            pass
        finally:
            try:
                if session.process.poll() is None:
                    vehicle.disarm()
            finally:
                vehicle.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime", type=Path, default=RUNTIME)
    fly(parser.parse_args().runtime)
