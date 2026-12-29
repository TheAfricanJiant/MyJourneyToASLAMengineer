"""Step 05 explainer: 5 sigma points instead of a Jacobian.

The landmark of unscented_demo.py: 5 m away, the direction more and more uncertain.
Left: the 5 sigma points in (range, bearing). Right: the same points moved to (x, y),
with the truth (5000 samples), the EKF (straight line) and the unscented guess.
Uses the real sigma_points of step 05. No ROS.

    python3 misc/draw_sigma_points.py

Writes 05_unscented_kf/4_project/images/sigma_points.gif.
"""
import os

import numpy as np
from matplotlib.figure import Figure

import explain

explain.use_step('05_unscented_kf')
from my_robot.unscented import sigma_points  # noqa: E402


OUT = os.path.join(explain.REPO, '05_unscented_kf', '4_project', 'images', 'sigma_points.gif')


def to_xy(p):
    return np.array([p[0] * np.cos(p[1]), p[0] * np.sin(p[1])])


def ring(mu, sigma):
    a = np.linspace(0, 2 * np.pi, 60)
    return mu[:, None] + 2 * np.linalg.cholesky(sigma) @ np.array([np.cos(a), np.sin(a)])


def main():
    rng = np.random.default_rng(1)
    fig = Figure(figsize=(11, 4.6), dpi=100)
    gif = explain.Gif(fig, fps=10)
    left = fig.add_axes([0.05, 0.13, 0.27, 0.74])
    right = fig.add_axes([0.38, 0.13, 0.36, 0.74])
    words = fig.add_axes([0.76, 0.05, 0.24, 0.9])
    sizes = list(np.linspace(0.03, 0.6, 40)) + [0.6] * 15
    for k, s_bearing in enumerate(sizes):
        mu, sigma = np.array([5.0, np.pi / 2]), np.diag([0.1 ** 2, s_bearing ** 2])
        samples = rng.multivariate_normal(mu, sigma, 3000)
        moved_samples = np.array([to_xy(p) for p in samples])
        J = np.array([[np.cos(mu[1]), -mu[0] * np.sin(mu[1])], [np.sin(mu[1]), mu[0] * np.cos(mu[1])]])
        ekf = to_xy(mu), J @ sigma @ J.T
        points, w = sigma_points(mu, sigma)
        moved = np.array([to_xy(p) for p in points])
        mean = w @ moved
        ukf = mean, (moved - mean).T @ (w[:, None] * (moved - mean))
        truth = moved_samples.mean(0), np.cov(moved_samples.T)

        left.clear()
        left.plot(samples[:, 1], samples[:, 0], '.', color='0.8', markersize=2)
        left.plot(points[:, 1], points[:, 0], 'x', color='tab:blue', markersize=10, markeredgewidth=2)
        left.set(xlim=(np.pi / 2 - 1.9, np.pi / 2 + 1.9), ylim=(4.5, 5.5),
                 xlabel='bearing [rad]', ylabel='range [m]')
        left.set_title('before: range and bearing', fontsize=10)
        left.grid(alpha=0.3)

        right.clear()
        right.plot(*moved_samples.T, '.', color='0.8', markersize=2)
        for (m, s), color, name in ((truth, 'k', 'truth: 3000 samples'),
                                    (ekf, 'tab:red', 'EKF: straight line (Jacobian)'),
                                    (ukf, 'tab:blue', 'UKF: from the 5 points')):
            right.plot(*m, 'o', color=color, markersize=6)
            right.plot(*ring(m, s), color=color, linewidth=2, label=name)
        right.plot(*moved.T, 'x', color='tab:blue', markersize=10, markeredgewidth=2)
        right.set(xlim=(-5.5, 5.5), ylim=(0.5, 6.5), xlabel='x [m]', ylabel='y [m]')
        right.set_aspect('equal')
        right.grid(alpha=0.3)
        right.legend(loc='lower center', fontsize=8)
        right.set_title(f'after: x, y.  bearing noise {np.degrees(s_bearing):.0f} deg.  '
                        f'mean y: truth {truth[0][1]:.2f}, EKF {ekf[0][1]:.2f}, UKF {mean[1]:.2f}',
                        fontsize=9)

        words.clear()
        words.axis('off')
        text = [
            ('unscented.py', 12, 'bold', 'black'),
            ('sigma_points(mu, sigma)', 9.5, 'normal', 'mono'),
            ('the mean, plus and minus one step', 9, 'normal', '0.4'),
            ('in every direction: 2n + 1 = 5 points', 9, 'normal', '0.4'),
            ('', 9, 'normal', 'black'),
            ('moved = [to_xy(p) for p in pts]', 9.5, 'normal', 'mono'),
            ('the real curve, no Jacobian', 9, 'normal', '0.4'),
            ('', 9, 'normal', 'black'),
            ('mean = w @ moved', 9.5, 'normal', 'mono'),
            ('sigma = weighted spread of moved', 9.5, 'normal', 'mono'),
            ('', 9, 'normal', 'black'),
            *((('Wide noise: the 5 points bend with', 9.5, 'bold', 'tab:blue'),
               ('the bow, the straight line cannot.', 9.5, 'bold', 'tab:blue')) if s_bearing > 0.25 else
              (('Small noise: all three agree.', 9.5, 'bold', 'tab:green'),
               ('A short piece of curve is straight.', 9.5, 'bold', 'tab:green'))),
        ]
        y = 0.97
        for line, size, weight, color in text:
            words.text(0, y, line, fontsize=size, weight=weight, va='top',
                       family='monospace' if color == 'mono' else None,
                       color='black' if color == 'mono' else color)
            y -= 0.07
        gif.add(hold=2 if k in (0, len(sizes) - 1) else 1)
    gif.save(OUT)


if __name__ == '__main__':
    main()
