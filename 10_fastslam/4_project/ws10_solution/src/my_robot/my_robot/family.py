"""The whole family on one recording:  ros2 run my_robot family run1"""
import sys

import matplotlib
import numpy as np

from my_robot.eif import EIF
from my_robot.ekf import EKF
from my_robot.ekf_slam import EKFSlam
from my_robot.plots import summary
from my_robot.replay import read_bag, run
from my_robot.ukf import UKF
from my_robot.world import PILLARS

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def normalized(m):
    """Every entry between 0 and 1, like the pictures in lecture 9."""
    d = np.sqrt(np.diag(m))
    return np.abs(m / np.outer(d, d))


def main():
    steps = read_bag(sys.argv[1])
    print('filter  error [m]  inside 95%  time per step [ms]')
    logs = {}
    for name, Filter in (('EKF', EKF), ('UKF', UKF), ('EIF', EIF)):
        logs[name], ms = run(Filter(), steps)
        _, error, inside = summary(logs[name])
        print(f'{name}     {error:6.3f}     {inside:5.0f}%      {ms:6.2f}')
    biggest = max(np.hypot(*(a[2] - b[2])[:2]) for a, b in zip(logs['EKF'], logs['EIF']))
    print(f'biggest difference between EKF and EIF: {biggest:.1e} m')

    slam = EKFSlam(len(PILLARS))
    for _, _, motion, landmarks in steps:
        slam.predict(motion)
        slam.correct(landmarks)
    fig, axes = plt.subplots(1, 2, figsize=(11, 5))
    for ax, m, title in zip(axes, (slam.sigma, np.linalg.inv(slam.sigma)), ('covariance', 'information')):
        m = normalized(m)
        small = 100 * (m < 0.05).mean()
        picture = ax.imshow(m, cmap='Greys', vmin=0, vmax=1)
        ax.set_title(f'{title}: {small:.0f}% nearly zero')
        ax.set_xticks([1] + [3.5 + 2 * i for i in range(8)], ['robot'] + [f'p{i}' for i in range(1, 9)])
        ax.set_yticks([1] + [3.5 + 2 * i for i in range(8)], ['robot'] + [f'p{i}' for i in range(1, 9)])
        print(f'{title}: {small:.0f}% of the entries are nearly zero')
    fig.colorbar(picture, ax=axes, shrink=0.8)
    fig.savefig('matrices.png', dpi=110, bbox_inches='tight')
    print('Saved matrices.png')


if __name__ == '__main__':
    main()
