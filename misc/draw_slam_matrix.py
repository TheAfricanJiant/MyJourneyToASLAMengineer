"""Step 04 explainer: the one big mu and sigma of EKF SLAM, filling up during a lap.

Uses the real EKFSlam of step 04 on a made-up lap (no ROS, no Gazebo).
Left: the map. Right: sigma as a picture: how strongly each pair of numbers is
linked. When an old pillar is seen again, the links pull the whole map back.

    python3 misc/draw_slam_matrix.py

Writes 04_ekf_slam/4_project/images/slam_matrix.gif.
"""
import os

import numpy as np
from matplotlib.figure import Figure

import explain

explain.use_step('04_ekf_slam')
from my_robot.ekf_slam import EKFSlam  # noqa: E402
from my_robot.plots import ellipse  # noqa: E402
from my_robot.world import PILLARS  # noqa: E402

OUT = os.path.join(explain.REPO, '04_ekf_slam', '4_project', 'images', 'slam_matrix.gif')
NAMES = ['x', 'y', 'θ'] + [f'{n}{c}' for n in PILLARS for c in 'xy']


def main():
    rng = np.random.default_rng(2)
    slam = EKFSlam(len(PILLARS))
    fig = Figure(figsize=(11, 4.8), dpi=100)
    gif = explain.Gif(fig, fps=12)
    ax = fig.add_axes([0.04, 0.08, 0.46, 0.84])
    mat = fig.add_axes([0.56, 0.1, 0.33, 0.78])
    note = fig.add_axes([0.9, 0.1, 0.1, 0.78])
    path, closed = [], None
    first_seen = {}
    for k, truth, seen in explain.pillar_lap(slam, rng):
        for number, *_ in seen:
            if number in first_seen and k - first_seen[number] > 60 and closed is None:
                closed = (k, number)
            first_seen.setdefault(number, k)
        path.append(slam.mu[:3].copy())
        if k % 2:
            continue

        ax.clear()
        for number, p in PILLARS.items():
            ax.plot(*p, '+', color='0.3', markersize=10, markeredgewidth=2)
        for row in seen:
            ax.plot(*np.array([truth[:2], PILLARS[int(row[0])]]).T, color='tab:green', linewidth=1)
        for number in slam.seen:
            at = slam.at(number)
            ax.plot(*ellipse(slam.mu[at], slam.sigma[at, at]), color='tab:purple')
            ax.annotate(str(number), slam.mu[at], fontsize=8, color='tab:purple',
                        xytext=(4, 4), textcoords='offset points')
        ax.plot(*np.array(path)[:, :2].T, color='tab:blue', linewidth=1)
        ax.plot(*ellipse(slam.mu, slam.sigma), color='tab:blue', linewidth=2)
        ax.plot(*truth[:2], 's', color='0.3', markersize=7)
        ax.set(xlim=(-2.5, 10.5), ylim=(-2.5, 7.5), xticks=[], yticks=[])
        ax.set_aspect('equal')
        loop = closed is not None and k - closed[0] < 25
        ax.set_title(f'loop closed: pillar {closed[1]} again! The whole map snaps back' if loop
                     else f'step {k}: {len(slam.seen)} of 8 pillars on my map',
                     loc='left', fontsize=11, color='tab:red' if loop else 'black')

        std = np.sqrt(np.diag(slam.sigma))
        link = np.abs(slam.sigma / np.outer(std, std))
        unknown = np.diag(slam.sigma) > 100
        link[unknown, :] = np.nan
        link[:, unknown] = np.nan
        mat.clear()
        mat.imshow(link, cmap='Blues', vmin=0, vmax=1)
        mat.set_xticks(range(len(NAMES)), NAMES, fontsize=6, rotation=90)
        mat.set_yticks(range(len(NAMES)), NAMES, fontsize=6)
        for edge in [2.5] + [2.5 + 2 * i for i in range(1, 8)]:
            mat.axhline(edge, color='white', linewidth=1)
            mat.axvline(edge, color='white', linewidth=1)
        mat.set_title(f'sigma: {len(NAMES)} x {len(NAMES)}. Dark = strongly linked', fontsize=10)
        note.clear()
        note.axis('off')
        note.text(0, 0.98, 'mu =\n[x, y, θ,\n 1x, 1y,\n 2x, 2y,\n ...\n 8x, 8y]', fontsize=9,
                  va='top', family='monospace')
        note.text(0, 0.45, 'white:\nnot seen yet\n(sigma 1000)', fontsize=8, va='top', color='0.4')
        note.text(0, 0.2, 'blue ellipse:\nrobot\npurple:\npillars', fontsize=8, va='top', color='0.4')
        gif.add(hold=4 if loop and k - closed[0] < 2 else 1)
    gif.save(OUT)


if __name__ == '__main__':
    main()
