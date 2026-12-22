import unittest

import cv2
import numpy as np

from examples.aigp.racing.geometry import landmark_covariance, map_pose, translation_direction, triangulate_views


class TranslationTest(unittest.TestCase):
    def test_uncertain_landmarks_do_not_pull_the_pose(self):
        rng = np.random.default_rng(31)
        k = np.array([[320., 0, 320], [0, 320, 180], [0, 0, 1]])
        true = rng.uniform([-3., -2., 5.], [3., 2., 30.], (40, 3))
        position = np.array([1., -.3, .8])
        camera = true-position
        h = camera @ k.T
        pixels = h[:, :2]/h[:, 2:]
        mapped = true.copy()
        mapped[20:] += [8., -5., 12.]
        covariance = np.zeros((40, 3, 3))
        covariance[20:] = np.eye(3)*1e6
        weighted = map_pose(mapped, pixels, k, np.eye(3), position+[.1, .1, .1], landmark_covariances=covariance)
        np.testing.assert_allclose(weighted[0], position, atol=.001)
        uniform = map_pose(mapped, pixels, k, np.eye(3), position+[.1, .1, .1])
        self.assertGreater(np.linalg.norm(uniform[0]-position), .1)
        clean = map_pose(true, pixels, k, np.eye(3), position+[.1, .1, .1])
        zero = map_pose(true, pixels, k, np.eye(3), position+[.1, .1, .1], landmark_covariances=covariance*0)
        np.testing.assert_allclose(clean[0], zero[0], atol=1e-6)

    def test_depth_covariance_matches_pixel_noise(self):
        rng = np.random.default_rng(19)
        k = np.array([[320., 0, 320], [0, 320, 180], [0, 0, 1]])
        point = np.array([2., .7, 30.])
        times = np.linspace(0, 1, 12)
        positions = np.column_stack((times*2, times*.2, times*.4))
        rotations = np.repeat(np.eye(3)[None], 12, axis=0)
        camera = point-positions
        h = camera @ k.T
        pixels = h[:, :2]/h[:, 2:]
        predicted = landmark_covariance(point, rotations, positions, k, .2)
        samples = [triangulate_views(pixels+rng.normal(0, .2, pixels.shape), rotations, positions, k) for _ in range(300)]
        empirical = np.cov(np.array(samples).T)
        np.testing.assert_allclose(np.diag(empirical)/np.diag(predicted), np.ones(3), atol=.25)
        weak = landmark_covariance(point, rotations, positions*.1, k, .2)
        self.assertGreater(weak[2, 2], predicted[2, 2]*70)
        self.assertIsNone(landmark_covariance(point, rotations, np.zeros_like(positions), k, .2))

    def test_image_points_correct_gyro_bias(self):
        rng = np.random.default_rng(8)
        world = rng.uniform([-3., -2., 5.], [3., 2., 30.], (50, 3))
        k = np.array([[320., 0, 320], [0, 320, 180], [0, 0, 1]])
        true_position = np.array([.7, -.4, .5])
        true_rotation = cv2.Rodrigues(np.array([.04, -.02, .01]))[0]
        camera = (world-true_position) @ true_rotation.T
        projected = camera @ k.T
        pixels = projected[:, :2]/projected[:, 2:]+rng.normal(0, .1, (50, 2))
        pixels[:2] += [12., -8.]
        biased = cv2.Rodrigues(np.radians([.6, -.3, .2]))[0] @ true_rotation
        result = map_pose(world, pixels, k, biased, np.array([.5, -.2, .4]))
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result[0], true_position, atol=.02)
        error = cv2.Rodrigues(result[1] @ true_rotation.T)[0]
        self.assertLess(np.linalg.norm(error), np.radians(.1))

    def test_multiview_depth_with_pixel_noise(self):
        rng = np.random.default_rng(3)
        k = np.array([[320., 0, 320], [0, 320, 180], [0, 0, 1]])
        times = np.linspace(0, 1, 12)
        positions = np.column_stack((times*1.5, times*.3, times*3))
        rotations = np.array([cv2.Rodrigues(np.array([t*.03, -t*.05, t*.02]))[0] for t in times])
        errors = [[], []]
        for point in rng.uniform([-4, -3, 10], [4, 3, 60], (100, 3)):
            camera = np.einsum('nij,nj->ni', rotations, point-positions)
            projected = camera @ k.T
            pixels = projected[:, :2]/projected[:, 2:]
            np.testing.assert_allclose(triangulate_views(pixels, rotations, positions, k), point, atol=1e-7)
            noisy = pixels+rng.normal(0, .2, pixels.shape)
            for case, indices in enumerate(([0, 11], np.arange(12))):
                estimated = triangulate_views(noisy[indices], rotations[indices], positions[indices], k)
                self.assertIsNotNone(estimated)
                errors[case].append(np.linalg.norm(estimated-point))
        rms = [np.sqrt(np.mean(np.array(error)**2)) for error in errors]
        self.assertLess(rms[1], .8*rms[0])

    def test_no_translation_has_no_depth(self):
        rotations = np.array([cv2.Rodrigues(np.array([0., t*.05, 0.]))[0] for t in range(4)])
        camera = rotations @ np.array([1., .5, 8.])
        pixels = camera[:, :2]/camera[:, 2:]
        self.assertIsNone(triangulate_views(pixels, rotations, np.zeros((4, 3)), np.eye(3)))

    def test_translation_with_rotation_and_depth(self):
        rng = np.random.default_rng(4)
        world = rng.uniform([-2., -1.5, 3.], [2., 1.5, 12.], (60, 3))
        intrinsics = np.array([[320., 0, 320], [0, 320, 180], [0, 0, 1]])
        rotation, _ = cv2.Rodrigues(np.array([.02, -.03, .01]))

        def project(points):
            image = points @ intrinsics.T
            return image[:, :2]/image[:, 2:]

        for displacement in ([.2, -.1, .6], [-.2, .1, -.6]):
            with self.subTest(displacement=displacement):
                expected = np.array(displacement)/np.linalg.norm(displacement)
                first, second = project(world), project((world-displacement) @ rotation.T)
                direction, positive, _ = translation_direction(first, second, intrinsics, rotation)
                np.testing.assert_allclose(direction, expected, atol=1e-10)
                self.assertTrue(positive.all())
        self.assertIsNone(translation_direction(project(world), project(world @ rotation.T), intrinsics, rotation))

    def test_missing_constraints(self):
        points = np.array([[1., 2.], [3., 4.]])
        self.assertIsNone(translation_direction(points, points, np.eye(3), np.eye(3)))


if __name__ == '__main__':
    unittest.main()
