"""Step 11 explainer: Gauss-Newton calibrates the wheels, one iteration at a time.

The real calibrate code of step 11 on the drive1 recording of step 08: start with the
wrong wheel sizes, then show the path after every Gauss-Newton step. Needs ROS sourced
(it reads a rosbag), no Gazebo.

    source /opt/ros/jazzy/setup.bash
    python3 misc/draw_gauss_newton.py

Writes 11_least_squares/4_project/images/gauss_newton.gif.
"""
import os

import numpy as np
from matplotlib.figure import Figure

import explain

explain.use_step('11_least_squares')
from my_robot.calibrate import REAL, WRONG, true_motion  # noqa: E402
from my_robot.house import WALLS  # noqa: E402
from my_robot.least_squares import gauss_newton  # noqa: E402
from my_robot.recording import Recording  # noqa: E402
from my_robot.wheels import calibration_error, path  # noqa: E402

OUT = os.path.join(explain.REPO, '11_least_squares', '4_project', 'images', 'gauss_newton.gif')
DRIVE = os.path.join(explain.REPO, '08_grid_maps', '4_project', 'ws08_solution', 'drive1')


def main():
    drive = Recording(DRIVE)
    turned = np.diff(drive.wheel_angles, axis=0)
    half = len(turned) // 2
    target = true_motion(drive.truth)[:half]
    steps = [np.array(WRONG, float)]
    for n in range(1, 6):  # the x after 1, 2, ... iterations
        x, history = gauss_newton(lambda x: calibration_error(x, turned[:half], target), WRONG, iterations=n)
        steps.append(x)
    history = gauss_newton(lambda x: calibration_error(x, turned[:half], target), WRONG)[1]
    truth = drive.truth - drive.truth[0] * [1, 1, 0]
    c, s = np.cos(truth[0, 2]), np.sin(truth[0, 2])

    def my_path(x):
        mine = path(x, turned)
        mine[:, :2] = mine[:, :2] @ np.array([[c, s], [-s, c]])  # start in the same direction
        return mine

    fig = Figure(figsize=(11, 4.8), dpi=100)
    gif = explain.Gif(fig, fps=10)
    ax = fig.add_axes([0.02, 0.06, 0.45, 0.86])
    curve = fig.add_axes([0.55, 0.58, 0.42, 0.32])
    words = fig.add_axes([0.55, 0.03, 0.43, 0.45])
    for k in range(len(steps)):
        # glide from the last x to this one, then hold
        for a in (np.linspace(0, 1, 8) if k else [1.0]) if k < 4 else [1.0]:
            x = steps[k - 1] + a * (steps[k] - steps[k - 1]) if k else steps[0]
            mine = my_path(x)
            error = np.hypot(*(mine - truth)[:, :2].T).mean()
            ax.clear()
            for x1, y1, x2, y2 in WALLS:
                ax.plot([x1, x2], [y1, y2], color='0.4', linewidth=2)
            ax.plot(*truth[:, :2].T, color='0.75', linewidth=6, label='true path')
            ax.plot(*mine[:, :2].T, color='tab:red' if k == 0 else 'tab:blue', linewidth=1.5,
                    label='path from my wheel sizes')
            ax.set(xlim=(-12, 16), ylim=(-12, 10), xticks=[], yticks=[])
            ax.set_aspect('equal')
            ax.legend(loc='lower left', fontsize=8)
            ax.set_title('wrong wheel sizes' if k == 0 else f'after Gauss-Newton step {k}',
                         loc='left', fontsize=12, weight='bold')
            curve.clear()
            curve.semilogy(range(len(history)), history, 'o-', color='0.7')
            curve.semilogy(range(min(k, len(history) - 1) + 1), history[:min(k, len(history) - 1) + 1],
                           'o-', color='tab:blue')
            curve.set(xlabel='step', ylabel='total error e·e', xticks=range(len(history)))
            curve.grid(alpha=0.3)
            words.clear()
            words.axis('off')
            rows = [('', 'radius left', 'radius right', 'wheel distance'),
                    ('now', *(f'{1000 * v:.1f} mm' for v in x)),
                    ('URDF', *(f'{1000 * v:.1f} mm' for v in REAL))]
            for r, row in enumerate(rows):
                for col, cell in enumerate(row):
                    words.text(col * 0.25, 0.95 - r * 0.14, cell, fontsize=9.5, va='top',
                               weight='bold' if r == 1 else 'normal')
            words.text(0, 0.45, f'average path error: {error:.2f} m', fontsize=11, weight='bold',
                       color='tab:red' if k == 0 else 'tab:blue', va='top')
            words.text(0, 0.28, 'Each step: e, J = calibration_error(x)\n'
                       '   H = J.T @ J,  b = J.T @ e,  x += solve(H, -b)', fontsize=9, va='top',
                       family='monospace')
            gif.add(hold=12 if a == 1.0 else 1)
    gif.save(OUT)


if __name__ == '__main__':
    main()
