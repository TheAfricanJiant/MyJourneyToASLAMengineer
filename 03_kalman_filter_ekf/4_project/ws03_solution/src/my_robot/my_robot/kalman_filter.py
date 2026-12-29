"""The plain (linear) Kalman filter. Lecture 4, slide 15.

Motion:  x_t = A x_(t-1) + B u_t + noise R
Sensor:  z_t = C x_t + noise Q
Only works when the world really is like this: straight lines, no sin or cos.
"""
import numpy as np


class KalmanFilter:
    def __init__(self, A, B, C, R, Q, mu, sigma):
        self.A, self.B, self.C, self.R, self.Q = (np.array(m, dtype=float) for m in (A, B, C, R, Q))
        self.mu = np.array(mu, dtype=float)
        self.sigma = np.array(sigma, dtype=float)

    def predict(self, u):
        """Slide 15, lines 2 and 3. The same as transform() in gaussians.py."""
        self.mu = self.A @ self.mu + self.B @ u
        self.sigma = self.A @ self.sigma @ self.A.T + self.R

    def correct(self, z):
        """Slide 15, lines 4 to 6. In 1D it is the same as multiply() in gaussians.py."""
        C = self.C
        K = self.sigma @ C.T @ np.linalg.inv(C @ self.sigma @ C.T + self.Q)  # Kalman gain
        self.mu = self.mu + K @ (z - C @ self.mu)
        self.sigma = (np.eye(len(self.mu)) - K @ C) @ self.sigma
