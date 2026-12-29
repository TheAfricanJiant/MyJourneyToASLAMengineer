"""Extended Kalman filter: where am I, if I know where the pillars are?"""
import numpy as np

from my_robot.geometry import normalize_angle
from my_robot.models import g, h, jacobian_G, jacobian_H, jacobian_V
from my_robot.motion_model import noise_sizes
from my_robot.world import SIGMA_BEARING, SIGMA_RANGE

Q = np.diag([SIGMA_RANGE ** 2, SIGMA_BEARING ** 2])  # sensor noise


class EKF:
    def __init__(self, mu=(0, 0, 0), sigma=1e-6 * np.eye(3)):
        self.mu = np.array(mu, dtype=float)
        self.sigma = np.array(sigma, dtype=float)

    def predict(self, motion):
        G, V = jacobian_G(self.mu, motion), jacobian_V(self.mu, motion)
        M = np.diag(np.square(noise_sizes(*motion)))  # noise of r1, t, r2 from project 02
        self.mu = g(self.mu, motion)
        self.sigma = G @ self.sigma @ G.T + V @ M @ V.T

    def correct(self, z, pillar):
        H = jacobian_H(self.mu, pillar)
        K = self.sigma @ H.T @ np.linalg.inv(H @ self.sigma @ H.T + Q)  # Kalman gain
        surprise = z - h(self.mu, pillar)
        surprise[1] = normalize_angle(surprise[1])
        self.mu = self.mu + K @ surprise
        self.mu[2] = normalize_angle(self.mu[2])
        self.sigma = (np.eye(3) - K @ H) @ self.sigma
