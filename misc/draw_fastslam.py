"""Step 10 explainer: what FastSLAM stores, against EKF SLAM, on the same lap.

EKF SLAM (step 04) keeps one big sigma: every pillar linked to every other one.
A FastSLAM particle knows its own path exactly, and then the pillars are no longer
linked: it keeps 8 small 2 x 2 EKFs, one per pillar. Both get the same made-up lap
of the pillar world (real ekf_slam.py and fastslam.py, no ROS).

    python3 misc/draw_fastslam.py

Writes 10_fastslam/4_project/images/what_is_stored.gif.
"""
import os

import numpy as np
from matplotlib.figure import Figure

import explain

explain.use_step('10_fastslam')
from my_robot.ekf_slam import EKFSlam  # noqa: E402
from my_robot.fastslam import FastSLAM  # noqa: E402
from my_robot.plots import ellipse  # noqa: E402
from my_robot.world import PILLARS  # noqa: E402

OUT = os.path.join(explain.REPO, '10_fastslam', '4_project', 'images', 'what_is_stored.gif')
PARTICLES = 100
NAMES = ['x', 'y', 'θ'] + [f'{n}{c}' for n in PILLARS for c in 'xy']


class Both:
    """Hands the same odometry and measurements to both filters."""

    def __init__(self):
        self.ekf, self.fast = EKFSlam(len(PILLARS)), FastSLAM(len(PILLARS), PARTICLES, seed=0)

    def predict(self, motion):
        self.ekf.predict(motion)
        self.fast.predict(motion)

    def correct(self, landmarks):
        self.ekf.correct(landmarks)
        self.fast.correct(landmarks)


def links(sigma):
    d = np.sqrt(np.abs(np.diag(sigma)))
    out = np.abs(sigma / np.outer(d, d))
    out[np.diag(sigma) > 100, :] = np.nan
    out[:, np.diag(sigma) > 100] = np.nan
    return out


def main():
    rng = np.random.default_rng(2)
    both = Both()
    fig = Figure(figsize=(12, 4.4), dpi=100)
    gif = explain.Gif(fig, fps=10)
    ax = fig.add_axes([0.02, 0.06, 0.3, 0.82])
    left = fig.add_axes([0.38, 0.12, 0.27, 0.72])
    right = fig.add_axes([0.71, 0.12, 0.27, 0.72])
    for k, truth, seen in explain.pillar_lap(both, rng):
        if k % 3:
            continue
        ekf, fast = both.ekf, both.fast
        b = fast.best
        ax.clear()
        for p in PILLARS.values():
            ax.plot(*p, '+', color='0.6', markersize=9, markeredgewidth=2)
        for n in ekf.seen:
            ax.plot(*ellipse(ekf.mu[ekf.at(n)], ekf.sigma[ekf.at(n), ekf.at(n)]), color='tab:blue', linewidth=1)
        for n in fast.seen:
            ax.plot(*ellipse(fast.mu[b, n], fast.sigma[b, n]), color='tab:red', linewidth=1)
        ax.plot(*fast.poses[:, :2].T, '.', color='tab:red', markersize=1, alpha=0.5)
        ax.plot(*truth[:2], 's', color='0.3', markersize=6)
        ax.set(xlim=(-2.5, 10.5), ylim=(-2.5, 7.5), xticks=[], yticks=[])
        ax.set_aspect('equal')
        ax.plot([], [], color='tab:blue', label='EKF SLAM map')
        ax.plot([], [], color='tab:red', label='FastSLAM: best particle')
        ax.legend(loc='upper left', fontsize=7)
        ax.set_title(f'step {k}: the same lap for both', fontsize=10, loc='left')

        left.clear()
        left.imshow(links(ekf.sigma), cmap='Blues', vmin=0, vmax=1)
        left.set_title(f'EKF SLAM: one sigma, {len(NAMES)} x {len(NAMES)}\n'
                       f'= {len(NAMES) ** 2} numbers, all linked', fontsize=10)

        block = np.full((len(NAMES), len(NAMES)), np.nan)
        block[:3, :3] = 1.0  # the pose: known exactly in this particle
        for n in fast.seen:
            i = slice(1 + 2 * n, 3 + 2 * n)
            block[i, i] = links(fast.sigma[b, n])
        right.clear()
        right.imshow(block, cmap='Reds', vmin=0, vmax=1)
        stored = 3 + 6 * len(PILLARS)  # pose, then per pillar: mean (2) and sigma (4)
        right.set_title(f'one FastSLAM particle: path + 8 tiny 2 x 2\n'
                        f'= {stored} numbers (x {PARTICLES} particles). No links', fontsize=10)
        for panel in (left, right):
            panel.set_xticks(range(len(NAMES)), NAMES, fontsize=6, rotation=90)
            panel.set_yticks(range(len(NAMES)), NAMES, fontsize=6)
        gif.add()
    for _ in range(12):
        gif.add()
    gif.save(OUT)


if __name__ == '__main__':
    main()
