"""The same drive, mapped with three different poses:  ros2 run my_robot three_maps drive1

Also saves house.pgm and house.yaml, made with the true pose. Step 09 uses that map.
"""
import sys

import matplotlib
import numpy as np

from my_robot.grid_map import GridMap
from my_robot.house import AREA, WALLS
from my_robot.map_files import save_map
from my_robot.recording import Recording

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def build_map(poses, drive):
    grid = GridMap(*AREA)
    for pose, ranges in zip(poses, drive.ranges):
        grid.update(pose, ranges, drive.angles)
    return grid


def show(ax, grid, title, path=None):
    x, y = grid.corner
    height, width = np.array(grid.l.shape) * grid.cell
    ax.imshow(1 - grid.probabilities(), cmap='gray', origin='lower', extent=(x, x + width, y, y + height), vmin=0, vmax=1)
    if path is not None:
        ax.plot(*path[:, :2].T, color='tab:blue', linewidth=1)
    ax.set(title=title, xlabel='x [m]')


def wrong_walls(grid):
    """How far the walls on my map are from the real ones, on average [m]."""
    row, column = np.nonzero(grid.probabilities() > 0.65)
    points = grid.corner + (np.array([column, row]).T + 0.5) * grid.cell
    w = np.array(WALLS, float)
    a, b = w[:, :2], w[:, 2:] - w[:, :2]
    s = np.clip(((points[:, None] - a) * b).sum(2) / (b * b).sum(1), 0, 1)
    return np.hypot(*(points[:, None] - a - s[..., None] * b).transpose(2, 0, 1)).min(1).mean()


def main():
    drive = Recording(sys.argv[1])
    print(len(drive), 'scans')
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.8), sharey=True)
    for ax, (name, poses) in zip(axes, (('wheels only', drive.wheels), ('my filter (step 07)', drive.filter),
                                        ('true pose', drive.truth))):
        grid = build_map(poses, drive)
        print(f'{name:20} walls are wrong by {100 * wrong_walls(grid):5.1f} cm')
        show(ax, grid, name, poses)
    save_map(grid, 'house')  # the last one: with the true pose
    axes[0].set_ylabel('y [m]')
    fig.tight_layout()
    fig.savefig('three_maps.png', dpi=100)
    print('Saved three_maps.png, house.pgm and house.yaml')


if __name__ == '__main__':
    main()
