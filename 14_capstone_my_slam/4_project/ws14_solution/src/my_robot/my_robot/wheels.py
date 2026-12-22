"""Wheel odometry from the angles of the two wheels, and how to calibrate it. Sheet 9 for a real robot."""
import numpy as np

from my_robot.geometry import t2v, v2t

SIGMA_DRIVE = 0.005  # how well I know the true motion between two scans [m]
SIGMA_TURN = 0.005   # [rad]


def motion(x, turned):
    """x = (radius left, radius right, distance between the wheels).
    turned: how far both wheels turned [rad], N x 2. Returns distance and turn, N x 2."""
    left, right = turned[:, 0] * x[0], turned[:, 1] * x[1]
    return np.array([(left + right) / 2, (right - left) / x[2]]).T


def calibration_error(x, turned, true_motion):
    """For Gauss-Newton: error and Jacobian of every step."""
    e = (motion(x, turned) - true_motion) / [SIGMA_DRIVE, SIGMA_TURN]
    left, right = turned.T
    J_drive = np.array([left / 2, right / 2, 0 * left]).T / SIGMA_DRIVE
    J_turn = np.array([-left / x[2], right / x[2], -(right * x[1] - left * x[0]) / x[2] ** 2]).T / SIGMA_TURN
    return np.hstack([e[:, 0], e[:, 1]]), np.vstack([J_drive, J_turn])


def path(x, turned):
    """Chain all the small motions (compute_trajectory.m)."""
    poses = [np.zeros(3)]
    for distance, turn in motion(x, turned):
        half = v2t([0, 0, turn / 2])  # on an arc: half of the turn, drive, the other half
        poses.append(t2v(v2t(poses[-1]) @ half @ v2t([distance, 0, 0]) @ half))
    return np.array(poses)
