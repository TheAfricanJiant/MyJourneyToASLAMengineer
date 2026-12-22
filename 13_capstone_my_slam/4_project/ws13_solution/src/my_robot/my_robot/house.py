"""The house: every wall as (x1, y1, x2, y2) in metres. The same as worlds/house.sdf."""
import numpy as np

WALLS = [
    (-1.5, -1.5, 6, -1.5), (6, -1.5, 6, -2.6), (6, -2.6, 8, -2.6), (8, -2.6, 8, -1.5), (8, -1.5, 9.5, -1.5),  # outside,
    (9.5, -1.5, 9.5, 5.4), (9.5, 5.4, 8.6, 6.5), (8.6, 6.5, -2.6, 6.5), (-2.6, 6.5, -2.6, 3.6),               # all around
    (-2.6, 3.6, -1.5, 3.6), (-1.5, 3.6, -1.5, -1.5),
    (1, 1, 2, 1), (3.2, 1, 7, 1), (7, 1, 7, 4), (7, 4, 6.2, 4), (5, 4, 1, 4), (1, 4, 1, 1),          # two rooms
    (4, 1, 4, 4),                                                                                    # between them
    (4.4, -1.5, 4.4, -0.9), (5.4, -1.5, 5.4, -0.9), (4.4, -0.9, 5.4, -0.9),                          # cupboard
    (9.5, 2.8, 8.9, 2.8), (9.5, 3.4, 8.9, 3.4), (8.9, 2.8, 8.9, 3.4),                                # shelf
    (2.4, 6.5, 2.4, 5.9), (3.0, 6.5, 3.0, 5.9), (2.4, 5.9, 3.0, 5.9),                                # fridge
    (-1.5, 1.6, -1.0, 2.2), (-1.0, 2.2, -1.5, 2.8),                                                  # fireplace
]
AREA = (-3.0, -3.0, 14.0, 11.0)  # what the maps show: x, y, width, height


def simulate_scan(pose, angles, max_range=6.0):
    """Perfect lidar, for tests without Gazebo: distance to the first wall for every beam."""
    w = np.array(WALLS, float)
    a, b = w[:, :2], w[:, 2:] - w[:, :2]
    d = np.array([np.cos(pose[2] + angles), np.sin(pose[2] + angles)]).T[:, None]  # beams x 1 x 2
    to_wall = a - pose[:2]
    cross = lambda p, q: p[..., 0] * q[..., 1] - p[..., 1] * q[..., 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        r = cross(to_wall, b) / cross(d, b)
        s = cross(to_wall, d) / cross(d, b)
    r = np.where((r > 0) & (s >= 0) & (s <= 1), r, np.inf).min(axis=1)
    return np.where(r < max_range, r, np.inf)
