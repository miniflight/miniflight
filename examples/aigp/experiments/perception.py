"""Camera observation costs for classical trajectory planning."""

import numpy as np
from scipy.spatial.transform import Rotation


def fov_visibility(rays, half_fov, near, sharpness=10.):
    angles = np.arctan2(np.abs(rays[..., :2]), rays[..., 2:3])
    margins = np.concatenate((half_fov - angles, rays[..., 2:3] - near), axis=-1)
    return (.5 + .5*np.tanh(sharpness*margins)).prod(axis=-1)


def bearing_information(rays, angular_variance, near):
    """Position information from unit bearings with isotropic angular noise."""
    distance = np.linalg.norm(rays, axis=-1)
    bearing = rays / np.maximum(distance[..., None], 1.e-12)
    transverse = np.eye(3) - bearing[..., :, None] * bearing[..., None, :]
    return transverse / (angular_variance * np.maximum(distance, near)**2)[..., None, None]


def gate_range_information(distance, width, incidence, focal, pixel_noise, near):
    """Range precision from apparent aperture width, with a close-view floor."""
    distance4 = distance**4 + near**4
    geometry = (width * incidence)**2
    variance = 2. * (pixel_noise/focal)**2 * distance4 + geometry*pixel_noise/distance4
    return geometry / variance


def landmark_information(corners, normals, width, half_fov, near, focal, pixel_noise):
    """Combine position information from fully observable apertures in camera coordinates."""
    rays = corners.mean(axis=-2)
    weight = fov_visibility(corners, half_fov, near).prod(axis=-1)
    bearing = bearing_information(rays, (pixel_noise / focal)**2, near)
    radial = gate_range_information(np.linalg.norm(rays, axis=-1), width, normals[..., 2], focal, pixel_noise, near)
    return (weight[..., None, None] * (bearing + radial[..., None, None] * np.eye(3))).sum(axis=-3)


def thrust_axis_pose(quaternions, rates, offset, offset_rate):
    """Turn about planned thrust and transform the body-rate feedforward."""
    turn = Rotation.from_euler("z", np.asarray(offset)[..., None])
    rotated = turn.inv().apply(rates)
    rotated[..., 2] += offset_rate
    return (Rotation.from_quat(quaternions) * turn).as_quat(), rotated


def camera_landmarks(position, attitude, corners, normals, camera_from_body):
    """Express world gate corners and normals at the supplied camera position."""
    frame = camera_from_body @ Rotation.from_quat(attitude).inv().as_matrix()
    rays = np.einsum("...ij,...gkj->...gki", frame, corners - position[..., None, None, :])
    return rays, np.einsum("...ij,gj->...gi", frame, normals)


def thrust_attitude(force, yaw):
    down = -force / np.maximum(np.linalg.norm(force, axis=-1, keepdims=True), 1.e-12)
    heading = np.stack((np.cos(yaw), np.sin(yaw), np.zeros_like(yaw)), axis=-1)
    forward = down[..., 2:] * heading
    forward[..., 2] = -np.sum(down * heading, axis=-1)
    forward /= np.maximum(np.linalg.norm(forward, axis=-1, keepdims=True), 1.e-12)
    return np.stack((forward, np.cross(down, forward), down), axis=-1)
