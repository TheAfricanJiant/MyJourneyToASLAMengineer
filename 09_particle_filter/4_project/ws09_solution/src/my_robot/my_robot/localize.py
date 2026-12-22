"""Run my particle filter on the recording, from an unknown start, and kidnap the robot halfway.

ros2 run my_robot localize drive1 house      (compares with AMCL if amcl.csv is here)
"""
import os
import sys
import time

import matplotlib
import numpy as np

from my_robot.house import WALLS
from my_robot.map_files import load_map
from my_robot.particle_filter import ParticleFilter
from my_robot.recording import Recording

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

FOUND = 0.3  # [m]: closer than this counts as "found"


def run(drive, grid, steps, seed=None):
    """steps: which scans to use. Leaving out scans is the same as carrying the robot to another place."""
    pf = ParticleFilter(grid, seed=seed)
    last, errors, clouds, start = steps[0], [], {}, time.perf_counter()
    for n, i in enumerate(steps):
        if i - last <= 1:  # after a jump, the wheels know nothing about it
            pf.predict(drive.filter[last], drive.filter[i])
        if n % 2 == 0:
            pf.correct(drive.ranges[i], drive.angles)
        if n in (0, 8, 60):
            clouds[n] = pf.poses.copy()
        errors.append(np.hypot(*(pf.estimate() - drive.truth[i])[:2]))
        last = i
    return np.array(errors), clouds, 1000 * (time.perf_counter() - start) / len(steps)


def found_after(errors, dt):
    """Seconds until the error is small and stays small for the next 2 s."""
    n = int(round(2 / dt))
    for i in range(len(errors) - n):
        if errors[i:i + n].max() < FOUND:
            return i * dt
    return np.inf


def main():
    drive, grid = Recording(sys.argv[1]), load_map(sys.argv[2])
    dt = np.median(np.diff(drive.time))
    everything = np.arange(len(drive))
    errors, clouds, ms = run(drive, grid, everything, seed=1)
    found = found_after(errors, dt)
    print(f'mine:  found after {found:.1f} s, then average error {100 * errors[int(found / dt):].mean():.1f} cm, {ms:.0f} ms per scan')
    times = [found_after(run(drive, grid, np.arange(i, i + int(12 / dt)), seed=i)[0], dt)
             for i in np.linspace(0, len(drive) - 13 / dt, 10).astype(int)]
    print(f'mine, 10 different places: found {np.isfinite(times).sum()} of 10 within 10 s, half of them after {np.median(times):.1f} s')
    if os.path.exists('amcl.csv'):
        t, e = np.loadtxt('amcl.csv', delimiter=',').T
        ok = [i for i in range(len(e)) if e[i:].max() < FOUND]
        print(f'AMCL:  found after {t[ok[0]]:.1f} s, then average error {100 * e[ok[0]:].mean():.1f} cm' if ok else 'AMCL:  never found the robot')

    # Kidnapping: the robot falls asleep at 30 s and wakes up at the place of 60 s
    jump = int(30 / dt)
    kidnapped, _, _ = run(drive, grid, np.r_[0:jump, 2 * jump:len(drive)], seed=2)
    print(f'after kidnapping: found again after {found_after(kidnapped[jump:], dt):.1f} s')

    fig, axes = plt.subplots(1, 4, figsize=(18, 4))
    for ax, (n, cloud) in zip(axes, clouds.items()):
        for x1, y1, x2, y2 in WALLS:
            ax.plot([x1, x2], [y1, y2], 'k', linewidth=1)
        ax.plot(*cloud[:, :2].T, '.', color='tab:red', markersize=1)
        ax.plot(*drive.truth[n, :2], 'o', color='tab:green', markersize=9, label='true robot')
        ax.set(title=f'after {n * dt:.0f} s', aspect='equal')
    axes[0].legend(fontsize=8, loc='upper right')
    axes[3].plot(np.arange(len(errors)) * dt, errors, label='normal drive')
    axes[3].plot(np.arange(len(kidnapped)) * dt, kidnapped, color='tab:orange', label='kidnapped at 30 s')
    axes[3].set(xlabel='time [s]', ylabel='error [m]', title='error of my particle filter')
    axes[3].legend(fontsize=8)
    axes[3].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig('localize.png', dpi=100)
    print('Saved localize.png')


if __name__ == '__main__':
    main()
