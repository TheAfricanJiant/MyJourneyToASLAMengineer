"""My own drive as a graph:  ros2 run my_robot close_loop drive1

Links between neighbours come from the wheels. Loop links are still faked from the true pose (plus noise).
In step 13 the lidar will find them.
"""
import sys

import matplotlib
import numpy as np

from my_robot.geometry import inverse, normalize_angle, relative, t2v, v2t
from my_robot.pose_graph import Links, optimize, pose_pose
from my_robot.recording import Recording
from my_robot.three_maps import build_map, show, wrong_walls

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

STEP = 0.5                                             # a new pose in the graph every 0.5 m or 0.5 rad
TRUST_WHEELS = np.diag(1 / np.square([0.05, 0.05, 0.1]))   # 5 cm and 6 degrees per link
TRUST_LOOP = np.diag(1 / np.square([0.05, 0.05, 0.02]))


def keyframes(poses, step=STEP):
    """Which scans become a pose in the graph?"""
    keep = [0]
    for i, p in enumerate(poses):
        d = relative(poses[keep[-1]], p)
        if np.hypot(d[0], d[1]) > step or abs(d[2]) > step:
            keep.append(i)
    return np.array(keep)


def find_loops(truth, rng, near=0.7, gap=10):
    """Faked: whenever the robot is back near an old pose, I get the true relative pose plus noise."""
    loops = []
    for j in range(len(truth)):
        old = np.hypot(*(truth[:max(0, j - gap), :2] - truth[j, :2]).T)
        if len(old) and old.min() < near:
            i = int(np.argmin(old))
            loops.append((i, j, relative(truth[i], truth[j]) + rng.normal(0, [0.05, 0.05, 0.02])))
    return loops


def spread_correction(poses, keep, better):
    """Scans between two graph poses move together with the graph pose before them."""
    result = []
    for i, p in enumerate(poses):
        k = np.searchsorted(keep, i, side='right') - 1
        result.append(t2v(v2t(better[k]) @ inverse(v2t(poses[keep[k]])) @ v2t(p)))
    return np.array(result)


def main():
    drive = Recording(sys.argv[1])
    keep = keyframes(drive.wheels)
    start, truth = drive.wheels[keep], drive.truth[keep]
    loops = find_loops(truth, np.random.default_rng(0))
    n = len(keep)
    print(f'{n} poses, {n - 1} wheel links, {len(loops)} loop links')

    groups = [Links(pose_pose, 3 * np.arange(n - 1), 3 * np.arange(1, n),
                    [relative(a, b) for a, b in zip(start, start[1:])], [TRUST_WHEELS] * (n - 1)),
              Links(pose_pose, [3 * i for i, _, _ in loops], [3 * j for _, j, _ in loops],
                    [z for _, _, z in loops], [TRUST_LOOP] * len(loops))]
    x, history = optimize(start.ravel(), groups)
    better = x.reshape(-1, 3)
    better[:, 2] = normalize_angle(better[:, 2])
    print('total error per iteration:', ' -> '.join(f'{h:.0f}' for h in history))

    fig, axes = plt.subplots(1, 2, figsize=(12, 5), sharey=True)
    for ax, (name, poses, all_poses) in zip(axes, (('before: wheels only', start, drive.wheels),
                                                   ('after closing the loops', better, spread_correction(drive.wheels, keep, better)))):
        error = np.hypot(*(poses - truth)[:, :2].T)
        grid = build_map(all_poses, drive)
        print(f'{name}: average error {error.mean():.2f} m, walls wrong by {100 * wrong_walls(grid):.0f} cm')
        show(ax, grid, name)
        ax.plot(*poses[:, :2].T, '.-', color='tab:blue', markersize=4, linewidth=0.8)
        for i, j, _ in loops:
            ax.plot(*poses[[i, j], :2].T, color='tab:red', linewidth=0.8)
    axes[0].plot([], [], color='tab:red', label='loop links')
    axes[0].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig('close_loop.png', dpi=100)
    print('Saved close_loop.png')


if __name__ == '__main__':
    main()
