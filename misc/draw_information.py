"""Step 06 explainer: sigma fills up, omega stays almost empty, during one SLAM lap.

The same made-up lap as draw_slam_matrix.py, with the real EKF SLAM. After each step:
sigma (covariance) and omega = inverse(sigma) (information), as pictures. On the map,
a line joins two pillars when omega links them: that is a graph, the start of step 12.

    python3 misc/draw_information.py

Writes 06_information_filter/4_project/images/information.gif.
"""
import os

import numpy as np
from matplotlib.figure import Figure

import explain

explain.use_step('06_information_filter')
from my_robot.ekf_slam import EKFSlam  # noqa: E402
from my_robot.plots import ellipse  # noqa: E402
from my_robot.world import PILLARS  # noqa: E402

OUT = os.path.join(explain.REPO, '06_information_filter', '4_project', 'images', 'information.gif')
NAMES = ['x', 'y', 'θ'] + [f'{n}{c}' for n in PILLARS for c in 'xy']
WEAK = 0.05  # a link below 5% of the strongest counts as "nearly zero"


def links(matrix, known):
    """How strongly each pair is linked, 0 to 1, only for what is on the map."""
    m = matrix[np.ix_(known, known)]
    d = np.sqrt(np.abs(np.diag(m)))
    return np.abs(m / np.outer(d, d))


def main():
    rng = np.random.default_rng(2)
    slam = EKFSlam(len(PILLARS))
    fig = Figure(figsize=(12, 4.4), dpi=100)
    gif = explain.Gif(fig, fps=12)
    ax = fig.add_axes([0.02, 0.06, 0.32, 0.84])
    panels = [fig.add_axes([0.38, 0.12, 0.28, 0.76]), fig.add_axes([0.7, 0.12, 0.28, 0.76])]
    for k, truth, seen in explain.pillar_lap(slam, rng):
        if k % 2:
            continue
        known = [i for i in range(len(NAMES)) if slam.sigma[i, i] < 100]
        omega = np.linalg.inv(slam.sigma[np.ix_(known, known)])
        pictures = [links(slam.sigma, known), links(omega, range(len(known)))]

        ax.clear()
        for p in PILLARS.values():
            ax.plot(*p, '+', color='0.6', markersize=9, markeredgewidth=2)
        on_map = sorted(slam.seen)
        names = [NAMES[i] for i in known]
        strong = pictures[1]
        for a in on_map:
            for b in on_map:
                if a < b:
                    i, j = names.index(f'{a}x'), names.index(f'{b}x')
                    if strong[i, j] > WEAK:
                        ax.plot(*np.array([slam.mu[slam.at(a)], slam.mu[slam.at(b)]]).T,
                                color='tab:purple', linewidth=3 * strong[i, j] + 0.5, alpha=0.7)
        for n in on_map:
            ax.plot(*slam.mu[slam.at(n)], 'o', color='tab:purple', markersize=7)
            ax.annotate(str(n), slam.mu[slam.at(n)], xytext=(5, 4), textcoords='offset points', fontsize=8)
        ax.plot(*ellipse(slam.mu, slam.sigma), color='tab:blue', linewidth=2)
        ax.plot(*truth[:2], 's', color='0.3', markersize=6)
        ax.set(xlim=(-2.5, 10.5), ylim=(-2.5, 7.5), xticks=[], yticks=[])
        ax.set_aspect('equal')
        ax.set_title('purple line: omega links 2 pillars', fontsize=10, loc='left')

        for panel, picture, name in zip(panels, pictures, ('covariance sigma', 'information omega')):
            panel.clear()
            panel.imshow(picture, cmap='Greys', vmin=0, vmax=0.5)
            panel.set_xticks(range(len(names)), names, fontsize=6, rotation=90)
            panel.set_yticks(range(len(names)), names, fontsize=6)
            empty = 100 * np.mean(picture < WEAK)
            panel.set_title(f'{name}: {empty:.0f}% nearly zero', fontsize=11,
                            color='tab:purple' if 'omega' in name else 'black')
        gif.add()
    for _ in range(15):
        gif.add()
    gif.save(OUT)


if __name__ == '__main__':
    main()
