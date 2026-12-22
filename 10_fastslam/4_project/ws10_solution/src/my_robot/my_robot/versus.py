"""EKF SLAM (step 04) against FastSLAM on the same recording:  ros2 run my_robot versus run1"""
import sys
import time

import matplotlib
import numpy as np

from my_robot.ekf_slam import EKFSlam
from my_robot.fastslam import FastSLAM
from my_robot.replay import read_bag
from my_robot.world import PILLARS

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def run_ekf(steps, pillars):
    slam, errors, start = EKFSlam(pillars), [], time.perf_counter()
    for truth, _, motion, landmarks in steps:
        slam.predict(motion)
        slam.correct(landmarks)
        errors.append(slam.mu[:2] - truth[:2])
    ms = 1000 * (time.perf_counter() - start) / len(steps)
    return rms(errors), {n: slam.mu[slam.at(n)] for n in slam.seen}, ms


def run_fast(steps, pillars, particles, seed=0):
    slam, errors, start = FastSLAM(pillars, particles, seed), [], time.perf_counter()
    for truth, _, motion, landmarks in steps:
        slam.predict(motion)
        slam.correct(landmarks)
        errors.append(slam.poses.mean(0)[:2] - truth[:2])
    ms = 1000 * (time.perf_counter() - start) / len(steps)
    return rms(errors), {n: slam.mu[slam.best, n] for n in slam.seen}, ms


def rms(errors):
    return np.sqrt(np.mean(np.sum(np.square(errors), axis=1)))


def map_error(found):
    return np.mean([np.hypot(*(p - PILLARS[n])) for n, p in found.items()])


def big_world(pillars, steps=30):
    """Made-up drive: the robot sees 5 pillars in every step. Only to measure the time."""
    rng = np.random.default_rng(0)
    return [(np.zeros(3), None, (0.0, 0.1, 0.0), [(n, 2.0, 0.1 * n % 3) for n in rng.choice(pillars, 5, replace=False) + 1])
            for _ in range(steps)]


def main():
    steps = read_bag(sys.argv[1])
    print(f'{"":22}path error  map error  time per step')
    path, found, ms = run_ekf(steps, len(PILLARS))
    maps = {'EKF SLAM': found}
    print(f'{"EKF SLAM":22}{path:7.2f} m {map_error(found):8.2f} m {ms:9.1f} ms')
    for particles in (10, 100, 1000):
        runs = [run_fast(steps, len(PILLARS), particles, seed) for seed in range(10)]  # it is random: average of 10 runs
        name = f'FastSLAM, {particles}'
        maps[name] = runs[0][1]
        print(f'{name:22}{np.mean([r[0] for r in runs]):7.2f} m {np.mean([map_error(r[1]) for r in runs]):8.2f} m '
              f'{np.mean([r[2] for r in runs]):9.1f} ms')

    print('\nTime per step with many pillars:   EKF SLAM   FastSLAM, 100')
    for pillars in (8, 100, 400):
        world = big_world(pillars)
        print(f'{pillars:4} pillars {run_ekf(world, pillars)[2]:30.1f} ms {run_fast(world, pillars, 100)[2]:10.1f} ms')

    fig, ax = plt.subplots(figsize=(7, 5.5))
    ax.plot(*np.array([s[0] for s in steps])[:, :2].T, color='0.75', linewidth=5, label='true path')
    ax.plot(*np.array(list(PILLARS.values())).T, 'k+', markersize=12, markeredgewidth=2, label='true pillars')
    for (name, found), style in zip(maps.items(), ('o', 'x', '^', 's')):
        ax.plot(*np.array(list(found.values())).T, style, markersize=6, label=name)
    ax.set(xlabel='x [m]', ylabel='y [m]', aspect='equal')
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig('versus.png', dpi=110)
    print('Saved versus.png')


if __name__ == '__main__':
    main()
