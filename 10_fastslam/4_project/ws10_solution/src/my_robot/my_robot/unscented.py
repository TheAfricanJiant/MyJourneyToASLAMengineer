"""The unscented transform: sheet 5, in Python."""
import numpy as np


def sigma_points(mu, sigma, lam=1.0):
    """The mean, plus and minus one step in every direction. One point per row."""
    n = len(mu)
    spread = np.linalg.cholesky((n + lam) * sigma).T
    points = np.vstack([mu, mu + spread, mu - spread])
    weights = np.full(2 * n + 1, 1 / (2 * (n + lam)))
    weights[0] = lam / (n + lam)
    return points, weights


def mean_with_angle(points, weights, angle):
    """Weighted mean. Column number `angle` is an angle, so average its sin and cos."""
    mean = weights @ points
    mean[angle] = np.arctan2(weights @ np.sin(points[:, angle]), weights @ np.cos(points[:, angle]))
    return mean
