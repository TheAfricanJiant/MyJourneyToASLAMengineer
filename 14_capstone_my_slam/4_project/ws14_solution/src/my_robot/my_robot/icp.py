"""Scan matching with ICP: which motion puts the new scan on top of the old walls? No ROS in here."""
import numpy as np
from scipy.spatial import cKDTree

from my_robot.geometry import normalize_angle

SIGMA_WALL = 0.1                                        # [m], bigger than the lidar noise: walls are not perfect
TRUST_WHEELS = np.diag(1 / np.square([0.1, 0.1, 0.1]))  # the wheels decide where the walls say nothing


def scan_to_points(ranges, angles, max_range=6.0):
    """Points in the robot frame, and for every point the direction out of the wall."""
    hit = np.isfinite(ranges) & (ranges < max_range) & (ranges > 0)
    ranges = np.where(hit, ranges, np.nan)
    points = (ranges * np.array([np.cos(angles), np.sin(angles)])).T
    along = np.roll(points, -1, axis=0) - np.roll(points, 1, axis=0)  # from one neighbour to the other
    length = np.hypot(*along.T)
    normals = np.array([-along[:, 1], along[:, 0]]).T / length[:, None]
    good = hit & (length > 1e-6) & (length < 0.5)  # a big jump is not a wall
    return points[good], normals[good]


def icp(old_points, old_normals, new_points, guess, trust=TRUST_WHEELS, iterations=30, reach=1.0):
    """guess, trust: the first idea of the motion, and how much to believe it.
    Returns z (pose of the new scan seen from the old one), its information matrix, and the fit (0 to 1)."""
    tree, z, guess = cKDTree(old_points), np.array(guess, float), np.array(guess, float)
    for i in range(iterations):
        c, s = np.cos(z[2]), np.sin(z[2])
        moved = new_points @ np.array([[c, s], [-s, c]]) + z[:2]
        distance, nearest = tree.query(moved)                # 1) the closest old point
        use = distance < max(0.2, reach * 0.8 ** i)          # first look far, later only close
        if use.sum() < 10:
            break
        n, q, p = old_normals[nearest[use]], old_points[nearest[use]], new_points[use]
        e = np.sum(n * (moved[use] - q), axis=1)             # 2) distance to the wall
        turned = np.array([-s * p[:, 0] - c * p[:, 1], c * p[:, 0] - s * p[:, 1]]).T
        J = np.column_stack([n, np.sum(n * turned, axis=1)])
        w = 1 / (1 + (e / SIGMA_WALL) ** 2) / SIGMA_WALL ** 2 / 10  # far away = probably another wall
        prior = z - guess                                    # (beams are not independent, so / 10)
        prior[2] = normalize_angle(prior[2])
        H = J.T @ (w[:, None] * J) + trust             # 3) solve H dx = -b, like in step 11
        b = J.T @ (w * e) + trust @ prior
        dx = np.linalg.solve(H, -b)
        z += dx                                              # 4) move, and again
        if np.abs(dx).max() < 1e-4:
            break
    if use.sum() < 10:
        return guess, trust, 0.0
    return z, H, np.mean(distance < 0.1)
