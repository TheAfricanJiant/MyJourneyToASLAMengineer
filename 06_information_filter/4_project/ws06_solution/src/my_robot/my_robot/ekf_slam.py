"""EKF SLAM: the robot AND the pillars are in the state. Sheet 4, in Python.

mu = [x, y, theta, pillar 1 x, pillar 1 y, pillar 2 x, pillar 2 y, ...]
"""
import numpy as np

from my_robot.geometry import normalize_angle
from my_robot.models import g, h, jacobian_G, jacobian_H, jacobian_V
from my_robot.motion_model import noise_sizes
from my_robot.world import SIGMA_BEARING, SIGMA_RANGE

INF = 1000.0  # "I have no idea where this pillar is"


class EKFSlam:
    def __init__(self, pillars, R=None, Q=(SIGMA_RANGE ** 2, SIGMA_BEARING ** 2)):
        """pillars: how many. R: fixed motion noise (sheet 4), or None for the noise of project 02."""
        n = 3 + 2 * pillars
        self.mu = np.zeros(n)
        self.sigma = np.diag([1e-6] * 3 + [INF] * (n - 3))
        self.seen = set()
        self.R, self.Q = R, Q

    def at(self, number):
        """Where pillar `number` (1, 2, ...) is in the state."""
        return slice(1 + 2 * number, 3 + 2 * number)

    def predict(self, motion):
        G = np.eye(len(self.mu))  # pillars don't move
        G[:3, :3] = jacobian_G(self.mu[:3], motion)
        if self.R is None:
            V = jacobian_V(self.mu[:3], motion)
            R = V @ np.diag(np.square(noise_sizes(*motion))) @ V.T
        else:
            R = self.R
        self.mu[:3] = g(self.mu[:3], motion)
        self.sigma = G @ self.sigma @ G.T
        self.sigma[:3, :3] += R

    def correct(self, landmarks):
        """landmarks: list of (number, range, bearing), all from the same moment."""
        if len(landmarks) == 0:
            return
        H, surprise = [], []
        for number, distance, bearing in landmarks:
            number = int(number)
            at = self.at(number)
            if number not in self.seen:  # first time: put it on the map
                a = self.mu[2] + bearing
                self.mu[at] = self.mu[:2] + distance * np.array([np.cos(a), np.sin(a)])
                self.seen.add(number)
            robot_part = jacobian_H(self.mu[:3], self.mu[at])
            Hi = np.zeros((2, len(self.mu)))
            Hi[:, :3] = robot_part
            Hi[:, at] = -robot_part[:, :2]  # moving the pillar is the opposite of moving the robot
            expected = h(self.mu[:3], self.mu[at])
            H.append(Hi)
            surprise += [distance - expected[0], normalize_angle(bearing - expected[1])]
        H = np.vstack(H)
        Q = np.diag(list(self.Q) * len(landmarks))
        K = self.sigma @ H.T @ np.linalg.inv(H @ self.sigma @ H.T + Q)
        self.mu = self.mu + K @ np.array(surprise)
        self.mu[2] = normalize_angle(self.mu[2])
        self.sigma = (np.eye(len(self.mu)) - K @ H) @ self.sigma
