"""Unscented Kalman filter. Same inputs and outputs as ekf.py, but no Jacobians."""
import numpy as np

from my_robot.ekf import Q
from my_robot.geometry import normalize_angle
from my_robot.models import g, h
from my_robot.motion_model import noise_sizes
from my_robot.unscented import mean_with_angle, sigma_points


def difference(points, mean, angle):
    d = points - mean
    d[:, angle] = [normalize_angle(a) for a in d[:, angle]]
    return d


class UKF:
    def __init__(self, mu=(0, 0, 0), sigma=1e-6 * np.eye(3)):
        self.mu = np.array(mu, dtype=float)
        self.sigma = np.array(sigma, dtype=float)

    def predict(self, motion):
        # Pose and motion are both uncertain, so make points for all six numbers
        both = np.concatenate([self.mu, motion])
        sigma = np.zeros((6, 6))
        sigma[:3, :3] = self.sigma
        sigma[3:, 3:] = np.diag(np.square(noise_sizes(*motion)) + 1e-12)
        points, w = sigma_points(both, sigma)
        moved = np.array([g(p[:3], p[3:]) for p in points])
        self.mu = mean_with_angle(moved, w, angle=2)
        d = difference(moved, self.mu, angle=2)
        self.sigma = d.T @ (w[:, None] * d)

    def correct(self, z, pillar):
        points, w = sigma_points(self.mu, self.sigma)
        expected = np.array([h(p, pillar) for p in points])
        z_mean = mean_with_angle(expected, w, angle=1)
        dz = difference(expected, z_mean, angle=1)
        dx = difference(points, self.mu, angle=2)
        S = dz.T @ (w[:, None] * dz) + Q
        K = dx.T @ (w[:, None] * dz) @ np.linalg.inv(S)  # Kalman gain
        surprise = z - z_mean
        surprise[1] = normalize_angle(surprise[1])
        self.mu = self.mu + K @ surprise
        self.mu[2] = normalize_angle(self.mu[2])
        self.sigma = self.sigma - K @ S @ K.T
        self.sigma = (self.sigma + self.sigma.T) / 2  # keep it symmetric
