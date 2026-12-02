"""Batched evaluation of the exp010 dynamics and its unchanged constrained optimizer."""

import numpy as np

from miniflight.position import BodyRates, GRAVITY, collective_thrust
from target.aigp.controllers.classical.exp010_predictive_contour import Controller as PredictiveContour, constrained_moves, skew


SKEW_BASIS = np.stack([skew(axis) for axis in np.eye(3)])


class Controller(PredictiveContour):
    def horizon(self, position, velocity, attitude, gyro, baseline):
        self.horizon_slack = self.predicted_crossings = None
        gates = np.flatnonzero(self.crossing_times > self.phase + 1.e-5)[:2]
        if not len(gates):
            return None
        stop = min(self.finish, self.crossing_times[gates[-1]] + .08)
        offsets = np.array([.08, .20, .42, .72, 1.10, 1.65, 2.30])
        nodes = np.unique(np.r_[self.phase, self.phase + offsets[offsets < stop-self.phase-.025],
                                self.crossing_times[gates], stop])
        h = np.diff(nodes)
        blocks = len(h)
        mid = (nodes[:-1]+nodes[1:])*.5
        times = np.r_[nodes, mid]
        orientation = self.orientation(times)
        node_rot, mid_rot = orientation[:blocks+1], orientation[blocks+1:]
        R = mid_rot.as_matrix()
        node_delta = (node_rot[1:] * node_rot[:-1].inv()).as_rotvec()
        half_delta = (mid_rot * node_rot[:-1].inv()).as_rotvec()
        all_rates = np.stack([np.interp(times, self.pose_times, col) for col in self.rates.T], axis=1)
        node_rates, rates = all_rates[:blocks+1], all_rates[blocks+1:]

        # Sample every spline abscissa once per derivative. The gate tangents are unregistered in exp010.
        p = self.curve(nodes, 0)
        v = self.curve(times, 1)
        acc = self.curve(mid, 2)
        tangent = v[1:blocks+1].copy()
        tangent /= np.linalg.norm(tangent, axis=1, keepdims=True).clip(1.e-8)
        for values, query, order in ((p, nodes, 0), (v, times, 1), (acc, mid, 2)):
            early = query < self.crossing_times[0]
            if early.any():
                values[early] += self.registration(query[early], order)
        node_v, speeds = v[:blocks+1], v[blocks+1:]
        flow = mid_rot.inv().apply(speeds)
        coeff = np.asarray(self.config.body_resistance_per_m)
        drag = mid_rot.apply(coeff*flow*abs(flow))
        down = R[:, :, 2]
        thrust = np.sum(([0., 0., GRAVITY]-acc-drag)*down, axis=1)
        nominal = np.column_stack((rates, thrust))
        gain, bias, limit = self.calibration
        scale = np.r_[limit, 8.]
        low = (np.r_[-limit, max(0., self.force(0.))]-nominal)/scale
        high = (np.r_[limit, min(self.force_limit, self.force(1.))]-nominal)/scale

        drag_gain = (R * (2.*coeff*abs(flow))[:, None, :]) @ R.transpose(0, 2, 1)
        force_gain = (np.einsum('ni,ijk->njk', thrust[:, None]*down+drag, SKEW_BASIS)
                      - drag_gain @ np.einsum('ni,ijk->njk', speeds, SKEW_BASIS))
        decay = np.exp(-h[:, None]/self.rate_lag)
        area = self.rate_lag*(1.-decay)
        half_area = self.rate_lag*(1.-np.sqrt(decay))
        # Assemble the affine block dynamics for all intervals, then propagate the measurement and decision columns.
        derivative = np.zeros((blocks, 3, 12))
        derivative[:, :, 3:6] = -drag_gain
        derivative[:, :, 6:9] = force_gain
        derivative[:, :, 9:] = (force_gain @ R)*half_area[:, None, :]
        action = np.empty((blocks, 3, 4))
        action[:, :, :3] = (force_gain @ R)*(.5*h[:, None]-half_area)[:, None, :]
        action[:, :, 3] = -down
        initial_rate = node_rates[:-1]
        bias_angle = (R @ (half_area*initial_rate+(.5*h[:, None]-half_area)*rates)[:, :, None])[:, :, 0] - half_delta
        bias_acc = (force_gain @ bias_angle[:, :, None])[:, :, 0]
        A = np.broadcast_to(np.eye(12), (blocks, 12, 12)).copy()
        B = np.zeros((blocks, 12, 4))
        A[:, :3, 3:6] += h[:, None, None]*np.eye(3)
        A[:, :3] += .5*h[:, None, None]**2*derivative
        A[:, 3:6] += h[:, None, None]*derivative
        A[:, 6:9, 9:] = R*area[:, None, :]
        A[:, 9:, 9:] = np.eye(3)*decay[:, None, :]
        B[:, :3] = .5*h[:, None, None]**2*action
        B[:, 3:6] = h[:, None, None]*action
        B[:, 6:9, :3] = R*(h[:, None]-area)[:, None, :]
        B[:, 9:, :3] = np.eye(3)*(1.-decay)[:, None, :]
        B *= scale
        b = np.column_stack((p[:-1]+h[:, None]*node_v[:-1]+.5*h[:, None]**2*(acc+bias_acc)-p[1:],
                             node_v[:-1]+h[:, None]*(acc+bias_acc)-node_v[1:],
                             (R@(area*initial_rate+(h[:, None]-area)*rates)[:, :, None])[:, :, 0]-node_delta,
                             decay*initial_rate+(1.-decay)*rates-node_rates[1:]))
        n = 4*blocks
        states = np.empty((blocks+1, 12, n+1))
        states[0] = 0.
        states[0, :, 0] = np.r_[position-p[0], velocity-node_v[0], (attitude*node_rot[0].inv()).as_rotvec(), gyro-initial_rate[0]]
        for i in range(blocks):
            states[i+1] = A[i] @ states[i]
            states[i+1, :, 0] += b[i]
            states[i+1, :, 1+4*i:5+4*i] += B[i]

        contour = np.eye(3) - .85*tangent[:, :, None]*tangent[:, None, :]
        x = states[1:]
        stage_costs = np.sqrt(h)[:, None, None]*np.concatenate((2.*contour@x[:, :3], .40*x[:, 3:6], .65*x[:, 6:9]), axis=1)
        at = np.searchsorted(nodes, self.crossing_times[gates])
        frame = self.frames[gates].transpose(0, 2, 1)
        local_v = (frame @ node_v[at, :, None])[:, :, 0]
        slope = local_v[:, 1:]/local_v[:, :1].clip(.1)
        passage = (frame[:, 1:] - slope[:, :, None]*frame[:, :1]) @ states[at, :3]
        passage[:, :, 0] += (frame@(p[at]-self.centers[gates])[:, :, None])[:, 1:, 0]
        room = self.aperture - self.half_depth*abs(slope)
        cost = np.vstack((stage_costs.reshape(-1, n+1), (passage/room.clip(.05)[:, :, None]).reshape(-1, n+1)))
        prior = (np.r_[gain*np.array([baseline.roll_rate, baseline.pitch_rate, baseline.yaw_rate])+bias,
                       self.force(baseline.thrust)] - nominal[0])/scale
        initial = np.zeros(n) if self.previous_moves is None else np.column_stack([
            np.interp(mid, self.previous_moves[0], col) for col in self.previous_moves[1].T]).ravel()
        moves, self.horizon_slack, self.predicted_crossings = constrained_moves(
            cost, passage.reshape(-1, n+1), room.ravel(), low, high, tangent[-1]@x[-1, :3, 1:], prior, initial)
        self.previous_moves = mid, moves
        requested = nominal[0] + scale*moves[0]
        current_flow = attitude.inv().apply(velocity)
        realized = np.array([0., 0., GRAVITY])-attitude.apply(coeff*current_flow*abs(current_flow)+[0., 0., requested[3]])
        self.target = p[0], node_v[0], realized
        return BodyRates(*((requested[:3]-bias)/gain), collective_thrust(self.config, max(0., requested[3])))
