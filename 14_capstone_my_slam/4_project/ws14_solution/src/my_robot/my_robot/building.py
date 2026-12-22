"""My SLAM of step 13 on the MIT building:  ros2 run my_robot building csail

Compares with slam_toolbox if toolbox.csv and toolbox.yaml are here.
"""
import os
import sys

import matplotlib
import numpy as np

from my_robot.grid_map import GridMap
from my_robot.map_files import load_map, save_map
from my_robot.recording import Recording
from my_robot.run_slam import error, slam

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.transforms import Affine2D  # noqa: E402

RANGE = 15.0  # this lidar sees much further than the one on my robot
CELL = 0.1    # a big building: bigger cells


def lay_on(poses, truth):
    """The turn and shift [x, y, theta] that lays a path on the true one as well as possible.

    Every SLAM may choose its own direction for "east", so this is the fair way to compare two maps."""
    a, b = poses[:, :2] - poses[:, :2].mean(0), truth[:, :2] - truth[:, :2].mean(0)
    turn = np.arctan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
    c, s = np.cos(turn), np.sin(turn)
    return np.array([*(truth[:, :2].mean(0) - np.array([[c, -s], [s, c]]) @ poses[:, :2].mean(0)), turn])


def fair_error(poses, truth):
    x, y, turn = lay_on(poses, truth)
    c, s = np.cos(turn), np.sin(turn)
    return error(poses[:, :2] @ np.array([[c, s], [-s, c]]) + [x, y], truth[:, :2])


def draw(poses, drive, which):
    low, high = drive.truth[:, :2].min(0) - 12, drive.truth[:, :2].max(0) + 12
    grid = GridMap(*low, *(high - low), cell=CELL)
    for pose, i in zip(poses, which):
        grid.update(pose, drive.ranges[i], drive.angles, RANGE)
    return grid


def main():
    drive = Recording(sys.argv[1])
    everything = range(len(drive))
    mine, online, used, ms = slam(drive, drive.filter, max_range=RANGE)
    print(f'{len(used)} poses in the graph, {mine.loops} loop links, {ms:.0f} ms per scan')
    shift = np.zeros(3)  # only slam_toolbox needs one
    maps = [('odometry only', draw(drive.filter, drive, everything)), ('my SLAM', draw(mine.poses, drive, used))]
    print(f'{"odometry only":16} path error {fair_error(drive.filter, drive.truth):6.2f} m')
    print(f'{"my SLAM":16} path error {fair_error(online, drive.truth):6.2f} m while driving, '
          f'{fair_error(mine.poses, drive.truth[used]):.2f} m at the end')
    save_map(maps[1][1], 'my_building')
    if os.path.exists('toolbox.csv'):
        log = np.loadtxt('toolbox.csv', delimiter=',')
        truth = np.array([np.interp(log[:, 0], drive.time, c) for c in drive.truth.T]).T
        shift = lay_on(log[:, 1:], truth)
        print(f'{"slam_toolbox":16} path error {fair_error(log[:, 1:], truth):6.2f} m while driving '
              f'(map turned by {np.degrees(shift[2]):.0f} degrees)')
        maps.append(('slam_toolbox', load_map('toolbox')))
    maps.append(('known map', draw(drive.truth, drive, everything)))

    fig, axes = plt.subplots(1, len(maps), figsize=(4.6 * len(maps), 6.4), sharex=True, sharey=True)
    for ax, (name, g) in zip(axes, maps):
        height, width = np.array(g.l.shape) * g.cell
        turned = Affine2D().rotate(shift[2]).translate(*shift[:2]) if name == 'slam_toolbox' else Affine2D()
        ax.imshow(1 - g.probabilities(), cmap='gray', origin='lower', vmin=0, vmax=1,
                  extent=(g.corner[0], g.corner[0] + width, g.corner[1], g.corner[1] + height),
                  transform=turned + ax.transData)
        ax.set(title=name, xlabel='x [m]')
        ax.set_facecolor('0.5')
    low, high = drive.truth[:, :2].min(0) - 8, drive.truth[:, :2].max(0) + 8
    axes[0].set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), ylabel='y [m]')
    fig.tight_layout()
    fig.savefig('building.png', dpi=100)
    print('Saved building.png and my_building')


if __name__ == '__main__':
    main()
