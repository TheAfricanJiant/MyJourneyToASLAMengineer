"""Step 14 film: my SLAM maps the real MIT CSAIL building, scan by scan.

No Gazebo and no rosbag: it reads csail.log (sheet 7), adds the same drift as
carmen_to_bag.py and gives every scan to the real MySlam of step 13 (range 15 m,
cells of 10 cm, like building.py). Left: odometry only. Right: my SLAM.

    python3 misc/draw_building.py

Writes 14_capstone_my_slam/4_project/images/building.gif.
"""
import os

import numpy as np
from matplotlib.figure import Figure

import explain

explain.use_step('14_capstone_my_slam')
from my_robot.building import CELL, RANGE  # noqa: E402
from my_robot.carmen_to_bag import add_drift, read_log  # noqa: E402
from my_robot.grid_map import GridMap  # noqa: E402
from my_robot.my_slam import MySlam  # noqa: E402

OUT = os.path.join(explain.REPO, '14_capstone_my_slam', '4_project', 'images', 'building.gif')
LOG = os.path.join(explain.REPO, '08_grid_maps', '3_code', 'data', 'csail.log')
EVERY = 8  # one frame every 8 scans


def show(ax, grid, title):
    rows, columns = grid.l.shape
    ax.imshow(1 - grid.probabilities(), cmap='gray', vmin=0, vmax=1, origin='lower',
              extent=(grid.corner[0], grid.corner[0] + columns * grid.cell,
                      grid.corner[1], grid.corner[1] + rows * grid.cell))
    ax.set_title(title, loc='left', fontsize=10)


def main():
    scans = read_log(LOG)
    truth = np.array([s[4] for s in scans])
    drift = add_drift(truth)
    low, high = truth[:, :2].min(0) - 12, truth[:, :2].max(0) + 12
    view = truth[:, :2].min(0) - 6, truth[:, :2].max(0) + 6
    odom_grid = GridMap(*low, *(high - low), cell=CELL)
    slam, grid, used = MySlam(max_range=RANGE), GridMap(*low, *(high - low), cell=CELL), []

    fig = Figure(figsize=(11, 5.6), dpi=90)
    gif = explain.Gif(fig, fps=10)
    axes = fig.add_axes([0.01, 0.02, 0.48, 0.88]), fig.add_axes([0.51, 0.02, 0.48, 0.88])
    flash = 0
    for k, (_, start, step, ranges, _) in enumerate(scans):
        angles = start + step * np.arange(len(ranges))
        ranges = np.where(ranges > 50, np.inf, ranges)
        odom_grid.update(drift[k], ranges, angles, RANGE)
        loops = slam.loops
        if slam.add(drift[k], ranges, angles):
            used.append(k)
            if slam.loops > loops:  # the old poses moved: draw the whole map again
                grid = GridMap(*low, *(high - low), cell=CELL)
                for pose, i in zip(slam.poses, used):
                    a, b, r = scans[i][1], scans[i][2], scans[i][3]
                    grid.update(pose, np.where(r > 50, np.inf, r), a + b * np.arange(len(r)), RANGE)
                flash = 3
            else:
                grid.update(slam.poses[-1], ranges, angles, RANGE)
        if k % EVERY and k != len(scans) - 1:
            continue
        here = slam.where(drift[k])
        for ax in axes:
            ax.clear()
        show(axes[0], odom_grid, f'odometry only: {np.hypot(*(drift[k, :2] - truth[k, :2])):.2f} m off')
        axes[0].plot(*drift[:k + 1, :2].T, color='tab:red', linewidth=1)
        show(axes[1], grid, f'my SLAM: {np.hypot(*(here[:2] - truth[k, :2])):.2f} m off, '
                            f'{slam.loops} loops closed' + ('   LOOP!' if flash else ''))
        axes[1].plot(*slam.poses[:, :2].T, color='tab:blue', linewidth=1)
        for ax in axes:
            ax.plot(*truth[k, :2], 'o', color='tab:green', markersize=5)
            ax.set(xlim=(view[0][0], view[1][0]), ylim=(view[0][1], view[1][1]), xticks=[], yticks=[])
            ax.set_aspect('equal')
            ax.set_facecolor('0.5')
        fig.suptitle(f'MIT CSAIL, real laser data. scan {k + 1} of {len(scans)}', fontsize=11, x=0.01, ha='left')
        gif.add(hold=1)
        flash = max(0, flash - 1)
    gif.add(hold=25)
    gif.save(OUT, width=900, colors=32)


if __name__ == '__main__':
    main()
