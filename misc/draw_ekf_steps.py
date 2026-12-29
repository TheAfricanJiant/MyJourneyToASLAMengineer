"""Step 03 explainer: predict makes the ellipse grow, one pillar makes it shrink.

Uses the real EKF of step 03 (ekf.py, models.py). Top view, no ROS.

    python3 misc/draw_ekf_steps.py

Writes 03_kalman_filter_ekf/4_project/images/ekf_steps.gif.
"""
import os

import numpy as np
from matplotlib.figure import Figure

import explain

explain.use_step('03_kalman_filter_ekf')
from my_robot.ekf import EKF  # noqa: E402
from my_robot.models import h  # noqa: E402
from my_robot.motion_model import sample_motion  # noqa: E402
from my_robot.plots import ellipse  # noqa: E402

OUT = os.path.join(explain.REPO, '03_kalman_filter_ekf', '4_project', 'images', 'ekf_steps.gif')
PILLARS = [(2.2, 1.3), (4.6, -0.9)]
MOTION = (0.0, 0.25, 0.0)  # each step: turn r1, drive t, turn r2
CODE = [
    ('predict', 'mu = g(mu, motion)', 'move the guess, like the wheels say'),
    ('predict', 'sigma = G @ sigma @ G.T + V @ M @ V.T', 'the wheels are noisy: grow the ellipse'),
    ('correct', 'surprise = z - h(mu, pillar)', 'seen minus expected pillar'),
    ('correct', 'K = sigma @ H.T @ inv(H @ sigma @ H.T + Q)', 'how much to trust the sensor'),
    ('correct', 'mu = mu + K @ surprise', 'move the guess towards the truth'),
    ('correct', 'sigma = (I - K @ H) @ sigma', 'smaller ellipse: I know more now'),
]


def main():
    rng = np.random.default_rng(57)
    ekf = EKF(sigma=np.diag([0.01, 0.01, 0.002]))
    truth = np.zeros(3)
    fig = Figure(figsize=(11, 4.6), dpi=100)
    gif = explain.Gif(fig, fps=10)
    ax = fig.add_axes([0.05, 0.1, 0.5, 0.82])
    words = fig.add_axes([0.58, 0.05, 0.41, 0.9])
    trail_true, trail_mine = [truth[:2]], [ekf.mu[:2]]

    def draw(active, z=None, pillar=None, note=''):
        ax.clear()
        for p in PILLARS:
            ax.plot(*p, 'o', color='tab:orange', markersize=16)
        ax.plot(*np.array(trail_true).T, color='0.6', linewidth=5, label='true path')
        ax.plot(*np.array(trail_mine).T, color='tab:blue', label='my guess mu')
        ax.plot(*truth[:2], 's', color='0.3', markersize=9, label='true robot')
        ax.plot(*ekf.mu[:2], 'o', color='tab:blue', markersize=8)
        ax.fill(*ellipse(ekf.mu, ekf.sigma), color='tab:blue', alpha=0.25, label='95% ellipse, sigma')
        if z is not None:
            seen = truth[:2] + z[0] * np.array([np.cos(truth[2] + z[1]), np.sin(truth[2] + z[1])])
            ax.plot(*np.array([truth[:2], seen]).T, color='tab:green', linewidth=2,
                    label='z: what the sensor sees')
            ax.plot(*np.array([ekf.mu[:2], pillar]).T, '--', color='tab:blue',
                    label='h(mu): what I expect')
        ax.set(xlim=(-0.5, 5.5), ylim=(-1.6, 2.2))
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
        ax.legend(loc='upper left', fontsize=8, ncol=2)
        ax.set_title(note, loc='left', fontsize=11)
        words.clear()
        words.axis('off')
        words.text(0, 0.97, 'ekf.py', fontsize=12, weight='bold', va='top')
        for k, (part, line, why) in enumerate(CODE):
            y = 0.86 - k * 0.14 - (0.05 if part == 'correct' else 0)
            on = k == active
            words.text(0, y, line, family='monospace', fontsize=9.5, va='top',
                       color='black' if on else '0.6', weight='bold' if on else 'normal',
                       bbox=dict(facecolor='#fff2b3', edgecolor='none') if on else None)
            words.text(0.03, y - 0.055, why, fontsize=8.5, va='top',
                       color='tab:blue' if on else '0.7')
        words.text(-0.02, 0.89, 'predict', fontsize=8, color='0.4', rotation=90, va='top', ha='right')
        words.text(-0.02, 0.52, 'correct', fontsize=8, color='0.4', rotation=90, va='top', ha='right')
        gif.add()

    for pillar in PILLARS:
        for step in range(9):  # drive: predict only, the ellipse grows
            truth = sample_motion(truth, MOTION, rng)
            ekf.predict(MOTION)
            trail_true.append(truth[:2])
            trail_mine.append(ekf.mu[:2])
            draw(step % 2, note=f'predict {step + 1}: no pillar seen, the ellipse grows')
        z = h(truth, pillar) + rng.normal(0, [0.05, 0.02])
        for k in (2, 2, 2, 3, 3, 3):
            draw(k, z, pillar, 'a pillar is seen: compare z with h(mu)')
        ekf.correct(z, pillar)
        trail_mine.append(ekf.mu[:2])
        for k in (4, 4, 4, 5, 5, 5, 5, 5, 5):
            draw(k, None, pillar, 'corrected: the guess jumps, the ellipse shrinks')
    gif.save(OUT)


if __name__ == '__main__':
    main()
