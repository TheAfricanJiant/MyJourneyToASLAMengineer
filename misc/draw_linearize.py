"""Step 03 explainer: what the Jacobian G does, and when it stops working.

1000 robots with a slightly different heading drive 2 m (the real g of models.py).
The EKF does not move 1000 robots: it moves the ellipse with G (sigma' = G sigma G^T).
Small heading noise: the ellipse fits the cloud. Big heading noise: the cloud bends
into a banana and the ellipse no longer fits. That is why step 05 (UKF) exists.

    python3 misc/draw_linearize.py

Writes 03_kalman_filter_ekf/4_project/images/linearize.gif.
"""
import os

import numpy as np
from matplotlib.figure import Figure

import explain

explain.use_step('03_kalman_filter_ekf')
from my_robot.models import g, jacobian_G  # noqa: E402
from my_robot.plots import ellipse  # noqa: E402

OUT = os.path.join(explain.REPO, '03_kalman_filter_ekf', '4_project', 'images', 'linearize.gif')
MOTION = (0.0, 2.0, 0.0)  # drive 2 m straight


def main():
    rng = np.random.default_rng(1)
    start = np.zeros(3)
    fig = Figure(figsize=(10, 5.2), dpi=100)
    gif = explain.Gif(fig, fps=10)
    ax = fig.add_axes([0.06, 0.12, 0.5, 0.78])
    words = fig.add_axes([0.6, 0.05, 0.39, 0.9])
    sizes = list(np.linspace(0.03, 0.52, 45)) + [0.52] * 15
    for k, s_theta in enumerate(sizes):
        sigma = np.diag([0.02 ** 2, 0.02 ** 2, s_theta ** 2])
        robots = rng.multivariate_normal(start, sigma, 1000)
        moved = np.array([g(r, MOTION) for r in robots])
        G = jacobian_G(start, MOTION)
        mine = G @ sigma @ G.T
        inside = np.mean([(m[:2] - g(start, MOTION)[:2]) @ np.linalg.solve(mine[:2, :2], m[:2] - g(start, MOTION)[:2])
                          < 5.99 for m in moved])

        ax.clear()
        ax.plot(*start[:2], 's', color='0.3', markersize=10)
        ax.annotate('start', start[:2], xytext=(-10, -18), textcoords='offset points', fontsize=9)
        ax.plot(*moved[:, :2].T, '.', color='tab:red', markersize=2, alpha=0.5,
                label='1000 robots through g: the truth')
        ax.plot(*ellipse(g(start, MOTION), mine), color='tab:blue', linewidth=2.5,
                label='EKF: 95% ellipse of G sigma G^T')
        ax.set(xlim=(-0.4, 2.6), ylim=(-2.4, 2.4), xlabel='x [m]', ylabel='y [m]')
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
        ax.legend(loc='upper left', fontsize=8)
        ax.set_title(f'heading noise {np.degrees(s_theta):.0f} deg:  '
                     f'{100 * inside:.0f}% of the robots inside the ellipse', loc='left', fontsize=10)

        words.clear()
        words.axis('off')
        fits = s_theta < 0.25
        lines = [
            ('The EKF never moves 1000 robots.', 'black'),
            ('It moves only the ellipse, with the Jacobian G:', 'black'),
            ('    sigma = G @ sigma @ G.T', 'mono'),
            ('G is the slope of g at my guess: "if the heading', 'black'),
            ('is a bit off, how far off is the new x and y?"', 'black'),
            ('    G[1, 2] = t cos(theta) = 2 m per rad', 'mono'),
            ('', 'black'),
            (('Small noise: a straight line is a good copy of g,\nso the ellipse fits. '
              'This is how the EKF lives.') if fits else
             ('Big noise: g is not a straight line any more.\nThe robots bend into a banana. '
              'The ellipse\nstays straight and misses both ends.\nStep 05 (UKF) fixes this.'),
             'tab:blue' if fits else 'tab:red'),
        ]
        y = 0.95
        for text, color in lines:
            mono = color == 'mono'
            words.text(0, y, text, fontsize=9.5 if mono else 10, va='top',
                       family='monospace' if mono else None, color='black' if mono else color,
                       weight='bold' if color.startswith('tab') else 'normal')
            y -= 0.1 + 0.06 * text.count('\n')
        gif.add(hold=2 if k in (0, len(sizes) - 1) else 1)
    gif.save(OUT)


if __name__ == '__main__':
    main()
