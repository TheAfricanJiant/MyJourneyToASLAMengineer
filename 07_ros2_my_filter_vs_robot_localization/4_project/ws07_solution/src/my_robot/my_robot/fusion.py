"""Wheels and IMU together. The state now also has speeds: [x, y, theta, v, omega].

This is the same model that robot_localization uses in 2D.
"""
import numpy as np

from my_robot.geometry import normalize_angle

THETA, V, OMEGA = 2, 3, 4  # places in the state

# How much each number can change by itself in one second (variances).
# The same numbers are in config/theirs.yaml, to keep the comparison fair
PROCESS_NOISE = np.diag([1e-4, 1e-4, 1e-4, 0.1, 0.1])


def move(state, dt):
    """Constant speed for a short time dt."""
    x, y, theta, v, omega = state
    return np.array([x + v * np.cos(theta) * dt, y + v * np.sin(theta) * dt,
                     normalize_angle(theta + omega * dt), v, omega])


def jacobian(state, dt):
    """How the new state changes when the old state changes."""
    _, _, theta, v, _ = state
    F = np.eye(5)
    F[0, THETA], F[0, V] = -v * np.sin(theta) * dt, np.cos(theta) * dt
    F[1, THETA], F[1, V] = v * np.cos(theta) * dt, np.sin(theta) * dt
    F[THETA, OMEGA] = dt
    return F


class EKF:
    def __init__(self):
        self.mu = np.zeros(5)
        self.sigma = 1e-6 * np.eye(5)

    def predict(self, dt):
        F = jacobian(self.mu, dt)
        self.mu = move(self.mu, dt)
        self.sigma = F @ self.sigma @ F.T + PROCESS_NOISE * dt

    def correct(self, which, value, variance):
        """A sensor measured one number of the state directly, for example OMEGA."""
        H = np.eye(5)[[which]]
        K = self.sigma @ H.T / (self.sigma[which, which] + variance)  # Kalman gain
        self.mu = self.mu + K[:, 0] * (value - self.mu[which])
        self.mu[THETA] = normalize_angle(self.mu[THETA])
        self.sigma = (np.eye(5) - K @ H) @ self.sigma


class UKF(EKF):
    """Only predict is different: the sensors are linear, so correct stays the same."""

    def predict(self, dt):
        n, lam = 5, 1.0
        spread = np.linalg.cholesky((n + lam) * self.sigma).T
        points = np.array([move(p, dt) for p in np.vstack([self.mu, self.mu + spread, self.mu - spread])])
        w = np.full(2 * n + 1, 1 / (2 * (n + lam)))
        w[0] = lam / (n + lam)
        self.mu = w @ points
        self.mu[THETA] = np.arctan2(w @ np.sin(points[:, THETA]), w @ np.cos(points[:, THETA]))
        d = points - self.mu
        d[:, THETA] = [normalize_angle(a) for a in d[:, THETA]]
        self.sigma = d.T @ (w[:, None] * d) + PROCESS_NOISE * dt
