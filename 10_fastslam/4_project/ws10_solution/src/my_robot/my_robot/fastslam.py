"""FastSLAM 1.0: every particle has its own path and its own map. Sheet 8, in Python.

All particles are in the same numpy arrays, so there is no loop over the particles.
"""
import numpy as np

from my_robot.geometry import normalize_angle
from my_robot.motion_model import noise_sizes
from my_robot.world import SIGMA_BEARING, SIGMA_RANGE

Q = np.diag([SIGMA_RANGE ** 2, SIGMA_BEARING ** 2])


class FastSLAM:
    def __init__(self, pillars, particles=100, seed=None):
        self.rng = np.random.default_rng(seed)
        self.poses = np.zeros((particles, 3))
        self.log_w = np.zeros(particles)                     # log of the weights: no tiny numbers
        self.mu = np.zeros((particles, pillars + 1, 2))      # one small EKF per pillar (number 1, 2, ...)
        self.sigma = np.zeros((particles, pillars + 1, 2, 2))
        self.seen = set()

    def predict(self, motion):
        """Every particle makes the motion with its own noise."""
        r1, t, r2 = self.rng.normal(motion, noise_sizes(*motion), self.poses.shape).T
        direction = self.poses[:, 2] + r1
        self.poses += np.array([t * np.cos(direction), t * np.sin(direction), r1 + r2]).T
        self.poses[:, 2] = normalize_angle(self.poses[:, 2])

    def correct(self, landmarks):
        for number, distance, bearing in landmarks:
            self.see(int(number), distance, bearing)
        w = np.exp(self.log_w - self.log_w.max())
        w /= w.sum()
        if 1 / np.sum(w ** 2) < len(w) / 2:  # resample only when few particles do all the work
            self.resample(w)

    def see(self, number, distance, bearing):
        if number not in self.seen:  # first time: put it on every map
            a = self.poses[:, 2] + bearing
            self.mu[:, number] = self.poses[:, :2] + distance * np.array([np.cos(a), np.sin(a)]).T
            _, H = self.expected(number)
            H_inv = np.linalg.inv(H)
            self.sigma[:, number] = H_inv @ Q @ H_inv.transpose(0, 2, 1)
            self.seen.add(number)
            return
        expected, H = self.expected(number)
        Ht, sigma = H.transpose(0, 2, 1), self.sigma[:, number]
        S = H @ sigma @ Ht + Q
        K = sigma @ Ht @ np.linalg.inv(S)
        dz = np.array([distance, bearing]) - expected
        dz[:, 1] = normalize_angle(dz[:, 1])
        self.mu[:, number] += (K @ dz[:, :, None])[:, :, 0]
        self.sigma[:, number] = (np.eye(2) - K @ H) @ sigma
        fit = np.sum(dz * np.linalg.solve(S, dz[:, :, None])[:, :, 0], axis=1)
        self.log_w += -0.5 * fit - 0.5 * np.log(np.linalg.det(2 * np.pi * S))

    def expected(self, number):
        """What should every particle see, and the Jacobian for the pillar (measurement_model.m)."""
        dx, dy = (self.mu[:, number] - self.poses[:, :2]).T
        q = dx ** 2 + dy ** 2
        r = np.sqrt(q)
        z = np.array([r, normalize_angle(np.arctan2(dy, dx) - self.poses[:, 2])]).T
        return z, np.array([[dx / r, dy / r], [-dy / q, dx / q]]).transpose(2, 0, 1)

    def resample(self, w):
        """Low variance resampling, the same as in step 09."""
        n = len(w)
        pick = np.minimum(np.searchsorted(np.cumsum(w), (self.rng.random() + np.arange(n)) / n), n - 1)
        self.poses, self.mu, self.sigma = self.poses[pick], self.mu[pick], self.sigma[pick]
        self.log_w = np.zeros(n)

    @property
    def best(self):
        """The particle with the best weight: its path and map belong together."""
        return int(np.argmax(self.log_w))
