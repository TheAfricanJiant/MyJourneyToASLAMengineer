"""Step 13 explainer: ICP puts a new scan on top of the old walls, iteration by iteration.

Two perfect scans of the house (simulate_scan), 0.5 m and 0.3 rad apart. The wheels give
a wrong guess of that motion. The real icp() of step 13, stopped after 0, 1, 2, ...
iterations: closest old point, distance to the wall, solve, move, again. No ROS.

    python3 misc/draw_icp.py

Writes 13_capstone_my_slam/4_project/images/icp.gif.
"""
import os

import numpy as np
from matplotlib.figure import Figure
from scipy.spatial import cKDTree

import explain

explain.use_step('13_capstone_my_slam')
from my_robot.geometry import relative  # noqa: E402
from my_robot.house import simulate_scan  # noqa: E402
from my_robot.icp import icp, scan_to_points  # noqa: E402

OUT = os.path.join(explain.REPO, '13_capstone_my_slam', '4_project', 'images', 'icp.gif')
OLD, NEW = np.array([2.6, 2.5, 0.0]), np.array([3.0, 2.8, 0.3])   # two true poses
WRONG = np.array([0.25, 0.55, 0.05])  # what the wheels say about the motion (truth: see z_true)


def place(points, z):
    c, s = np.cos(z[2]), np.sin(z[2])
    return points @ np.array([[c, s], [-s, c]]) + z[:2]


def main():
    angles = np.linspace(-np.pi, np.pi, 360, endpoint=False)
    rng = np.random.default_rng(0)
    old_points, old_normals = scan_to_points(simulate_scan(OLD, angles) + rng.normal(0, 0.01, 360), angles)
    new_points, _ = scan_to_points(simulate_scan(NEW, angles) + rng.normal(0, 0.01, 360), angles)
    z_true = relative(OLD, NEW)
    tree = cKDTree(old_points)
    fig = Figure(figsize=(11, 5), dpi=100)
    gif = explain.Gif(fig, fps=3)
    ax = fig.add_axes([0.02, 0.05, 0.55, 0.85])
    words = fig.add_axes([0.6, 0.05, 0.39, 0.9])
    for k in list(range(0, 9)) + [8] * 4:
        z = WRONG if k == 0 else icp(old_points, old_normals, new_points, WRONG, iterations=k)[0]
        moved = place(new_points, z)
        distance, nearest = tree.query(moved)
        ax.clear()
        ax.plot(*old_points.T, '.', color='0.3', markersize=3, label='old scan (the walls I know)')
        for p, i in list(zip(moved, nearest))[::6]:
            if np.hypot(*(p - old_points[i])) < 1.0:
                ax.plot(*np.array([p, old_points[i]]).T, color='tab:orange', linewidth=0.6)
        ax.plot(*moved.T, '.', color='tab:red', markersize=3, label='new scan, placed with z')
        ax.plot(0, 0, 's', color='0.3', markersize=8)
        ax.plot(*z[:2], 's', color='tab:red', markersize=8)
        ax.plot([], [], color='tab:orange', label='1) closest old point')
        ax.set(xlim=(-4.5, 6), ylim=(-4.5, 4.5), xticks=[], yticks=[])
        ax.set_aspect('equal')
        ax.legend(loc='lower left', fontsize=8)
        good = 100 * np.mean(distance < 0.1)
        ax.set_title('start: the guess from the wheels' if k == 0 else f'after {k} ICP iteration' + 's' * (k > 1),
                     loc='left', fontsize=12, weight='bold')
        error = z - z_true
        words.clear()
        words.axis('off')
        lines = [
            ('icp.py, every iteration:', 11, 'bold', 'black'),
            ('1) the closest old point of every new point', 10, 'normal', 'tab:orange'),
            ('2) e = its distance to that wall (along the normal)', 10, 'normal', 'black'),
            ('3) H dx = -b, like Gauss-Newton in step 11', 10, 'normal', 'black'),
            ('4) z += dx: move the new scan, and again', 10, 'normal', 'tab:red'),
            ('', 6, 'normal', 'black'),
            (f'z = ({z[0]:+.2f} m, {z[1]:+.2f} m, {np.degrees(z[2]):+.1f}°)', 10.5, 'bold', 'mono'),
            (f'true ({z_true[0]:+.2f} m, {z_true[1]:+.2f} m, {np.degrees(z_true[2]):+.1f}°)', 10.5, 'normal', 'mono'),
            (f'off by {np.hypot(*error[:2]) * 100:.0f} cm and {abs(np.degrees(error[2])):.1f}°', 10.5, 'bold',
             'tab:green' if np.hypot(*error[:2]) < 0.03 else 'tab:red'),
            (f'{good:.0f}% of the new points are on an old wall', 10, 'normal', 'black'),
            ('', 6, 'normal', 'black'),
            ('This z becomes a link of the graph (step 12):', 10, 'normal', '0.4'),
            ('from one pose to the next, or a loop link.', 10, 'normal', '0.4'),
        ]
        y = 0.97
        for text, size, weight, color in lines:
            words.text(0, y, text, fontsize=size, weight=weight, va='top',
                       family='monospace' if color == 'mono' else None,
                       color='black' if color == 'mono' else color)
            y -= 0.075 if text else 0.03
        gif.add(hold=3 if k == 0 else 1)
    gif.save(OUT)


if __name__ == '__main__':
    main()
