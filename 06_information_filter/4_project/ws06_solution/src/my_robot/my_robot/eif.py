"""Extended information filter: the EKF, written with omega = inverse(sigma) and xi = omega * mu."""
import numpy as np

from my_robot.ekf import EKF, Q
from my_robot.geometry import normalize_angle
from my_robot.models import h, jacobian_H


class EIF:
    def __init__(self, mu=(0, 0, 0), sigma=1e-6 * np.eye(3)):
        self.omega = np.linalg.inv(sigma)
        self.xi = self.omega @ np.array(mu, dtype=float)

    @property
    def sigma(self):
        return np.linalg.inv(self.omega)

    @property
    def mu(self):
        return np.linalg.solve(self.omega, self.xi)

    def predict(self, motion):
        # The expensive part: go back to mu and sigma, predict, and return
        normal = EKF(self.mu, self.sigma)
        normal.predict(motion)
        self.omega = np.linalg.inv(normal.sigma)
        self.xi = self.omega @ normal.mu

    def correct(self, z, pillar):
        # The cheap part: information is simply added
        mu = self.mu
        H = jacobian_H(mu, pillar)
        surprise = z - h(mu, pillar)
        surprise[1] = normalize_angle(surprise[1])
        self.omega = self.omega + H.T @ np.linalg.inv(Q) @ H
        self.xi = self.xi + H.T @ np.linalg.inv(Q) @ (surprise + H @ mu)
