"""Receding-horizon contour control in physical body rates and collective acceleration."""

import numpy as np
from scipy.linalg import cho_factor, cho_solve
from scipy.spatial.transform import Rotation

from miniflight import BodyRates
from miniflight.position import GRAVITY, collective_thrust
from .exp005_clocked_reference import open_plan
from .exp007_axial_drag import Controller as AxialDrag


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def constrained_moves(cost, passage, room, low, high, progress, prior, initial):
    """Minimize contour, lag and control effort with hard actuator bounds and one aperture slack in metres."""
    matrix, offset = passage[:, 1:], passage[:, 0]
    hessian = cost[:, 1:].T @ cost[:, 1:] + .18*np.eye(len(initial))
    linear = cost[:, 1:].T @ cost[:, 0] - .12*progress
    hessian[:4, :4] += .65*np.eye(4)
    linear[:4] -= .65*prior
    # Scale variables and constraint rows before the fixed-budget ADMM iterations.
    n = len(initial)
    quadratic = np.zeros((n+1, n+1))
    quadratic[:n, :n], quadratic[n, n] = hessian, 240.
    scale = np.sqrt(quadratic.diagonal())
    gate = np.column_stack((np.vstack((matrix, -matrix)), -np.ones(2*len(matrix)))) / scale
    row_norm = np.linalg.norm(gate, axis=1)
    constraints = np.vstack((np.eye(n+1), gate/row_norm[:, None]))
    lower = np.r_[np.r_[low.ravel(), 0.]*scale, np.full(len(gate), -np.inf)]
    upper = np.r_[np.r_[high.ravel(), np.inf]*scale, np.r_[room-offset, room+offset]/row_norm]
    rho = .4
    system = quadratic/np.outer(scale, scale) + rho*constraints.T@constraints
    factor = cho_factor(system, check_finite=False)
    fixed = cho_solve(factor, -np.r_[linear, 0.]/scale, check_finite=False)
    step = cho_solve(factor, rho*constraints.T, check_finite=False)
    initial = np.clip(initial, low.ravel(), high.ravel())
    slack = max(0., np.max(abs(matrix@initial+offset)-room))
    projected = constraints @ (np.r_[initial, slack]*scale)
    dual = np.zeros_like(projected)
    for _ in range(40):
        solution = fixed + step @ (projected-dual)
        proposal = constraints@solution + dual
        projected = np.clip(proposal, lower, upper)
        dual = proposal - projected
    moves = np.clip(solution[:n]/scale[:n], low.ravel(), high.ravel())
    predicted = offset + matrix@moves
    return moves.reshape(-1, 4), max(0., np.max(abs(predicted)-room)), predicted.reshape(-1, 2)


class Controller(AxialDrag):
    def __init__(self, trajectory, config, rate_fit, estimate):
        def observe():
            self.measurement = estimate()
            return self.measurement

        super().__init__(trajectory, config, rate_fit, observe)
        with open_plan(trajectory) as plan:
            self.centers = plan['mpc_centers']
            self.frames = plan['mpc_gate_frames']
            self.aperture, self.half_depth = plan['mpc_aperture']
            self.force_limit = float(plan['mpc_force_limit'])
        if self.centers.shape != (len(self.crossing_times), 3) or self.frames.shape != (len(self.centers), 3, 3):
            raise ValueError('MPC requires one mapped aperture frame per planned crossing')
        self.rate_lag = np.array([max(.005, axis['delay_s'] + axis['lag_s']) for axis in rate_fit])
        self.previous_moves = None
        self.previous_attitude = None

    def force(self, throttle):
        if self.config.thrust_curve is None:
            return GRAVITY + (throttle-self.config.hover_thrust)*self.config.thrust_acceleration
        linear, quadratic = self.config.thrust_curve
        return throttle*(linear + quadratic*throttle)

    def horizon(self, position, velocity, attitude, gyro, baseline):
        self.horizon_slack = None
        self.predicted_crossings = None
        future = np.flatnonzero(self.crossing_times > self.phase + 1.e-5)[:2]
        if not len(future):
            return None
        # Include each gate at its actual crossing time. Short first moves let the aircraft react between images.
        stop = min(self.finish, self.crossing_times[future[-1]] + .08)
        offsets = np.array([.08, .20, .42, .72, 1.10, 1.65, 2.30])
        nodes = np.unique(np.r_[self.phase, self.phase + offsets[offsets < stop-self.phase-.025],
                                self.crossing_times[future], stop])
        step = np.diff(nodes)
        mid = (nodes[:-1] + nodes[1:]) * .5
        orientations = self.orientation(mid)
        rotations = orientations.as_matrix()
        speeds, acc = (np.stack([self.reference(t, order) for t in mid]) for order in (1, 2))
        reference_p, reference_v = (np.stack([self.reference(t, order) for t in nodes]) for order in (0, 1))
        node_rotations = self.orientation(nodes)
        rotation_step = (node_rotations[1:] * node_rotations[:-1].inv()).as_rotvec()
        rotation_half = (orientations * node_rotations[:-1].inv()).as_rotvec()
        node_rates = np.stack([np.interp(nodes, self.pose_times, w) for w in self.rates.T], axis=1)
        flow = orientations.inv().apply(speeds)
        drag = orientations.apply(self.config.body_resistance_per_m * flow * abs(flow))
        thrust = np.sum((np.array([0., 0., GRAVITY]) - acc - drag) * rotations[:, :, 2], axis=1)
        rates = np.stack([np.interp(mid, self.pose_times, w) for w in self.rates.T], axis=1)
        nominal = np.column_stack((rates, thrust))
        gain, bias, limit = self.calibration
        scale = np.r_[limit, 8.]
        low = (np.r_[-limit, max(0., self.force(0.))] - nominal) / scale
        high = (np.r_[limit, min(self.force_limit, self.force(1.))] - nominal) / scale

        # Each column propagates the effect of one decision. Column zero propagates measured state error.
        n = 4 * len(step)
        state = np.zeros((12, n + 1))
        ref_rotation = self.orientation(self.phase)
        state[:, 0] = np.r_[position - self.reference(self.phase, 0), velocity - self.reference(self.phase, 1),
                            (attitude * ref_rotation.inv()).as_rotvec(), gyro - node_rates[0]]
        costs, planes, room = [], [], []
        for i, (h, time, R) in enumerate(zip(step, nodes[1:], rotations)):
            move = np.zeros((4, n + 1))
            move[:, 1+4*i:5+4*i] = np.diag(scale)
            p, v, angle, rate = np.split(state, 4)
            decay = np.exp(-h / self.rate_lag)
            area = self.rate_lag * (1. - decay)
            half_area = self.rate_lag * (1. - np.sqrt(decay))
            rate[:, 0] += node_rates[i]
            move[:3, 0] = rates[i]
            mid_angle = angle + R @ (half_area[:, None]*rate + (.5*h-half_area)[:, None]*move[:3])
            mid_angle[:, 0] -= rotation_half[i]
            drag_gain = (R * (2.*np.asarray(self.config.body_resistance_per_m)*abs(flow[i]))) @ R.T
            force_gain = thrust[i]*skew(R[:, 2]) + skew(drag[i]) - drag_gain @ skew(speeds[i])
            acceleration = force_gain @ mid_angle - drag_gain @ v - R[:, 2, None]*move[3]
            state = np.vstack((p+h*v+.5*h*h*acceleration, v+h*acceleration,
                               angle+R @ (area[:, None]*rate + (h-area)[:, None]*move[:3]),
                               decay[:, None]*rate + (1.-decay)[:, None]*move[:3]))
            state[:, 0] += np.r_[reference_p[i]+h*reference_v[i]+.5*h*h*acc[i]-reference_p[i+1],
                                 reference_v[i]+h*acc[i]-reference_v[i+1], -rotation_step[i], -node_rates[i+1]]
            p, v, angle, _ = np.split(state, 4)
            tangent = self.curve(time, 1)
            tangent /= max(1.e-8, np.linalg.norm(tangent))
            contour = np.eye(3) - .85 * np.outer(tangent, tangent)
            costs.extend((np.sqrt(h)*2.*contour@p, np.sqrt(h)*.40*v, np.sqrt(h)*.65*angle))
            for gate in future[self.crossing_times[future] == time]:
                frame = self.frames[gate].T
                local_v = frame @ self.curve(time, 1)
                slope = local_v[1:] / max(.1, local_v[0])
                passage = (frame[1:] - slope[:, None]*frame[0]) @ p
                passage[:, 0] += (frame @ (self.curve(time) - self.centers[gate]))[1:]
                planes.append(passage)
                clearance = self.aperture - self.half_depth*abs(slope)
                costs.append(passage/np.maximum(.05, clearance[:, None]))
                room.extend(clearance)

        base_rate = gain*np.array([baseline.roll_rate, baseline.pitch_rate, baseline.yaw_rate]) + bias
        base_force = self.force(baseline.thrust)
        prior = (np.r_[base_rate, base_force] - nominal[0])/scale
        initial = np.zeros(n) if self.previous_moves is None else np.column_stack([
            np.interp(mid, self.previous_moves[0], col) for col in self.previous_moves[1].T]).reshape(-1)
        moves, self.horizon_slack, self.predicted_crossings = constrained_moves(
            np.vstack(costs), np.vstack(planes), np.asarray(room), low, high, tangent @ state[:3, 1:], prior, initial)
        self.previous_moves = mid, moves
        requested = nominal[0] + scale*moves[0]
        throttle = collective_thrust(self.config, max(0., requested[3]))
        flow = attitude.inv().apply(velocity)
        realized = np.array([0., 0., GRAVITY]) - attitude.apply(
            np.asarray(self.config.body_resistance_per_m)*flow*abs(flow) + [0., 0., requested[3]])
        self.target = self.reference(self.phase, 0), self.reference(self.phase, 1), realized
        return BodyRates(*((requested[:3]-bias)/gain), throttle)

    def step(self, state, telemetry, frames, race_state):
        baseline = super().step(state, telemetry, frames, race_state)
        if baseline is None or race_state.completed:
            return baseline
        stamp, position, velocity, angles = self.measurement
        attitude = Rotation.from_euler('xyz', angles)
        client = getattr(self, 'client', None)
        history = client().history if client is not None else ()
        gyro = np.zeros(3)
        if history:
            gyro = history[-1][4:7]
        elif self.previous_attitude is not None and stamp > self.previous_attitude[0]:
            gyro = (self.previous_attitude[1].inv()*attitude).as_rotvec()/(stamp-self.previous_attitude[0])
        self.previous_attitude = stamp, attitude
        return self.horizon(position, velocity, attitude, gyro, baseline) or baseline
