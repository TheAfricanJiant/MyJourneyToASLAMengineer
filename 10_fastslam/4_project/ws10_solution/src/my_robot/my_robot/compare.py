"""EKF against UKF on one recording:  ros2 run my_robot compare run1"""
import sys

import matplotlib
import numpy as np

from my_robot.ekf import EKF
from my_robot.plots import summary
from my_robot.replay import read_bag, run
from my_robot.ukf import UKF

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

FILTERS = {'EKF': EKF, 'UKF': UKF}
KNOWN = np.diag([1e-6] * 3)
LOST = np.diag([0.5 ** 2, 0.5 ** 2, 1.0 ** 2])  # start: 0.5 m and 1 rad (57 degrees) uncertain


def main():
    steps = read_bag(sys.argv[1])
    print(f'{len(steps)} steps\n')
    print('start      filter  error [m]  inside 95%  time per step [ms]')
    rng = np.random.default_rng(0)
    for name, Filter in FILTERS.items():
        log, ms = run(Filter(), steps)
        _, error, inside = summary(log)
        print(f'known      {name}     {error:6.3f}     {inside:5.0f}%      {ms:6.2f}')

    # Start 100 times with a wrong guess, and look at the first 100 steps
    starts = rng.multivariate_normal(np.zeros(3), LOST, 100)
    fig, ax = plt.subplots(figsize=(8, 4.5))
    for (name, Filter), color in zip(FILTERS.items(), ('tab:red', 'tab:blue', 'tab:green')):
        errors = []
        for guess in starts:
            log, ms = run(Filter(guess, LOST), steps[:100])
            errors.append([np.hypot(*(m[:2] - t[:2])) for t, _, m, _ in log])
        errors = np.array(errors)
        print(f'uncertain  {name}     {np.sqrt((errors ** 2).mean()):6.3f}         '
              f' lost at the end: {100 * (errors[:, -1] > 0.5).mean():.0f}%')
        ax.plot(np.sqrt((errors ** 2).mean(0)), color=color, label=name)
    ax.set(xlabel='step', ylabel='error [m]', title='100 runs with a bad starting guess')
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig('compare.png', dpi=110)
    print('Saved compare.png')


if __name__ == '__main__':
    main()
