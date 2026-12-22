"""My SLAM on a recording:  ros2 run my_robot run_slam drive1            (odometry: my filter of step 07)
                          ros2 run my_robot run_slam drive1 wheels     (harder: wheels only)

Compares with slam_toolbox if toolbox.csv and toolbox.yaml are here.
"""
import os
import sys
import time

import matplotlib
import numpy as np

from my_robot.grid_map import GridMap
from my_robot.house import AREA
from my_robot.map_files import load_map, save_map
from my_robot.my_slam import MySlam
from my_robot.recording import Recording
from my_robot.three_maps import build_map, show, wrong_walls

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def slam(drive, odometry, **settings):
    """Returns the SLAM, the pose at every scan (as known while driving), which scans are in the graph, ms per scan."""
    mine, online, used, start = MySlam(**settings), [], [], time.perf_counter()
    for i, (odom, ranges) in enumerate(zip(odometry, drive.ranges)):
        if mine.add(odom, ranges, drive.angles):
            used.append(i)
        online.append(mine.where(odom))
    return mine, np.array(online), used, 1000 * (time.perf_counter() - start) / len(drive)


def map_of(mine, used, drive, area=AREA, max_range=6.0):
    grid = GridMap(*area)
    for pose, i in zip(mine.poses, used):
        grid.update(pose, drive.ranges[i], drive.angles, max_range)
    return grid


def error(poses, truth):
    return np.hypot(*(poses - truth)[:, :2].T).mean()


def main():
    drive = Recording(sys.argv[1])
    wheels = 'wheels' in sys.argv[2:]
    odometry = drive.wheels if wheels else drive.filter
    mine, online, used, ms = slam(drive, odometry)
    grid, before = map_of(mine, used, drive), build_map(odometry, drive)
    print(f'{len(used)} poses in the graph, {mine.loops} loop links, {ms:.0f} ms per scan')
    print(f'{"":22}path error  walls wrong by')
    print(f'{"odometry only":22}{error(odometry, drive.truth):7.2f} m {100 * wrong_walls(before):10.1f} cm')
    print(f'{"my SLAM":22}{error(online, drive.truth):7.2f} m {100 * wrong_walls(grid):10.1f} cm')
    save_map(grid, 'my_map')

    maps = [('odometry only', before, odometry), ('my SLAM', grid, mine.poses)]
    if not wheels and os.path.exists('toolbox.csv'):
        theirs, log = load_map('toolbox'), np.loadtxt('toolbox.csv', delimiter=',')
        truth = np.array([np.interp(log[:, 0], drive.time, c) for c in drive.truth.T]).T
        print(f'{"slam_toolbox":22}{error(log[:, 1:], truth):7.2f} m {100 * wrong_walls(theirs):10.1f} cm')
        maps.append(('slam_toolbox', theirs, log[:, 1:]))
    fig, axes = plt.subplots(1, len(maps), figsize=(5.4 * len(maps), 4.6), sharey=True)
    for ax, (name, g, path) in zip(axes, maps):
        show(ax, g, name, path)
        ax.set(xlim=(AREA[0], AREA[0] + AREA[2]), ylim=(AREA[1], AREA[1] + AREA[3]))
    for i, j, *_, loop in mine.links:
        if loop:
            axes[1].plot(*mine.poses[[i, j], :2].T, color='tab:red', linewidth=1)
    fig.tight_layout()
    fig.savefig('run_slam.png', dpi=100)
    print('Saved run_slam.png and my_map')


if __name__ == '__main__':
    main()
