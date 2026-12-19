"""Motion g, sensor h, and their Jacobians. Sheet 3, exercise 2."""
import numpy as np

from my_robot.geometry import normalize_angle


def g(pose, motion):
    """Where am I after turn r1, drive t, turn r2?"""
    x, y, theta = pose
    r1, t, r2 = motion
    return np.array([x + t * np.cos(theta + r1),
                     y + t * np.sin(theta + r1),
                     normalize_angle(theta + r1 + r2)])


def jacobian_G(pose, motion):
    """How the new pose changes when the OLD POSE changes. Exercise 2(a)."""
    a, t = pose[2] + motion[0], motion[1]
    return np.array([[1, 0, -t * np.sin(a)],
                     [0, 1, t * np.cos(a)],
                     [0, 0, 1]])


def jacobian_V(pose, motion):
    """How the new pose changes when the MOTION (r1, t, r2) changes."""
    a, t = pose[2] + motion[0], motion[1]
    return np.array([[-t * np.sin(a), np.cos(a), 0],
                     [t * np.cos(a), np.sin(a), 0],
                     [1, 0, 1]])


def h(pose, pillar):
    """Which range and bearing do I expect for this pillar?"""
    dx, dy = pillar[0] - pose[0], pillar[1] - pose[1]
    return np.array([np.hypot(dx, dy), normalize_angle(np.arctan2(dy, dx) - pose[2])])


def jacobian_H(pose, pillar):
    """How the expected range and bearing change when the pose changes. Exercise 2(b)."""
    dx, dy = pillar[0] - pose[0], pillar[1] - pose[1]
    q = dx ** 2 + dy ** 2
    r = np.sqrt(q)
    return np.array([[-dx / r, -dy / r, 0],
                     [dy / q, -dx / q, -1]])
