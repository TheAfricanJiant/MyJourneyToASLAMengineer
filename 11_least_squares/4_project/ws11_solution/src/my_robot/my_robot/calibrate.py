"""Somebody typed the wrong wheel sizes. Find the right ones from a drive:  ros2 run my_robot calibrate drive1"""
import sys

import matplotlib
import numpy as np

from my_robot.geometry import relative
from my_robot.least_squares import gauss_newton
from my_robot.recording import Recording
from my_robot.wheels import calibration_error, path

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

WRONG = [0.055, 0.052, 0.33]  # what the robot believes: radius left, radius right, distance between the wheels [m]
REAL = [0.05, 0.05, 0.28]     # what is in the URDF


def true_motion(poses):
    """Distance and turn between one pose and the next one."""
    steps = np.array([relative(a, b) for a, b in zip(poses, poses[1:])])
    return np.array([np.copysign(np.hypot(*steps[:, :2].T), steps[:, 0]), steps[:, 2]]).T


def main():
    drive = Recording(sys.argv[1])
    turned = np.diff(drive.wheel_angles, axis=0)
    half = len(turned) // 2  # learn from the first half, test on the whole drive
    target = true_motion(drive.truth)[:half]
    x, history = gauss_newton(lambda x: calibration_error(x, turned[:half], target), WRONG)
    print('total error per step:', ' -> '.join(f'{h:.0f}' for h in history))
    print('              radius left  radius right  wheel distance')
    for name, values in (('wrong', WRONG), ('calibrated', x), ('in the URDF', REAL)):
        print(f'{name:12}' + ''.join(f'{1000 * v:10.2f} mm' for v in values))

    truth = drive.truth - drive.truth[0] * [1, 1, 0]
    fig, ax = plt.subplots(figsize=(7, 5.5))
    ax.plot(*truth[:, :2].T, color='0.75', linewidth=7, label='true path')
    for name, values, color in (('wrong wheels', WRONG, 'tab:red'), ('calibrated wheels', x, 'tab:blue')):
        mine = path(values, turned)
        c, s = np.cos(truth[0, 2]), np.sin(truth[0, 2])
        mine[:, :2] = mine[:, :2] @ np.array([[c, s], [-s, c]])  # start in the same direction
        error = np.hypot(*(mine - truth)[:, :2].T)
        print(f'{name}: average error {error.mean():.2f} m, at the end {error[-1]:.2f} m')
        ax.plot(*mine[:, :2].T, color=color, label=name)
    ax.set(xlabel='x [m]', ylabel='y [m]', aspect='equal')
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig('calibrate.png', dpi=110)
    print('Saved calibrate.png')


if __name__ == '__main__':
    main()
