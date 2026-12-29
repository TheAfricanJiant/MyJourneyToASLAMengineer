"""Step 12 explainer: the pose graph of my own drive, optimized one iteration at a time.

The real close_loop code of step 12 on drive1: 93 poses from the wheels, wheel links
between neighbours (blue), loop links where the robot came back (red, faked as in
close_loop.py). Each Gauss-Newton iteration pulls the whole graph straight, and the
map built from it gets sharp. Needs ROS sourced (reads a rosbag), no Gazebo.

    source /opt/ros/jazzy/setup.bash
    python3 misc/draw_pose_graph.py

Writes 12_graph_slam/4_project/images/pose_graph.gif.
"""
import os

import numpy as np
from matplotlib.figure import Figure

import explain

explain.use_step('12_graph_slam')
from my_robot.close_loop import TRUST_LOOP, TRUST_WHEELS, find_loops, keyframes, spread_correction  # noqa: E402
from my_robot.geometry import normalize_angle, relative  # noqa: E402
from my_robot.pose_graph import Links, optimize, pose_pose  # noqa: E402
from my_robot.recording import Recording  # noqa: E402
from my_robot.three_maps import build_map  # noqa: E402

OUT = os.path.join(explain.REPO, '12_graph_slam', '4_project', 'images', 'pose_graph.gif')
DRIVE = os.path.join(explain.REPO, '08_grid_maps', '4_project', 'ws08_solution', 'drive1')


def main():
    drive = Recording(DRIVE)
    keep = keyframes(drive.wheels)
    start, truth = drive.wheels[keep], drive.truth[keep]
    loops = find_loops(truth, np.random.default_rng(0))
    n = len(keep)
    groups = [Links(pose_pose, 3 * np.arange(n - 1), 3 * np.arange(1, n),
                    [relative(a, b) for a, b in zip(start, start[1:])], [TRUST_WHEELS] * (n - 1)),
              Links(pose_pose, [3 * i for i, _, _ in loops], [3 * j for _, j, _ in loops],
                    [z for _, _, z in loops], [TRUST_LOOP] * len(loops))]
    states, errors = [start.copy()], []
    for k in range(1, 5):
        x, history = optimize(start.ravel(), groups, iterations=k)
        poses = x.reshape(-1, 3)
        poses[:, 2] = normalize_angle(poses[:, 2])
        states.append(poses)
    history = optimize(start.ravel(), groups)[1]

    fig = Figure(figsize=(11, 4.8), dpi=100)
    gif = explain.Gif(fig, fps=10)
    graph = fig.add_axes([0.01, 0.05, 0.48, 0.85])
    world = fig.add_axes([0.51, 0.05, 0.48, 0.85])
    for k, poses in enumerate(states):
        grid = build_map(spread_correction(drive.wheels, keep, poses), drive)
        error = np.hypot(*(poses - truth)[:, :2].T).mean()
        for a in ([1.0] if k == 0 else np.linspace(0, 1, 6)):
            now = states[k - 1] + a * (poses - states[k - 1]) if k else poses
            graph.clear()
            graph.plot(*truth[:, :2].T, color='0.85', linewidth=6, label='true path')
            for i, j, _ in loops:
                graph.plot(*now[[i, j], :2].T, color='tab:red', linewidth=1)
            graph.plot(*now[:, :2].T, '-', color='tab:blue', linewidth=0.8)
            graph.plot(*now[:, :2].T, 'o', color='tab:blue', markersize=3)
            graph.plot([], [], color='tab:red', label=f'{len(loops)} loop links')
            graph.plot([], [], 'o-', color='tab:blue', markersize=3, label=f'{n} poses, {n - 1} wheel links')
            graph.set(xlim=(-3.5, 11), ylim=(-3.5, 8), xticks=[], yticks=[])
            graph.set_aspect('equal')
            graph.legend(loc='upper left', fontsize=7)
            graph.set_title('wheels only: the graph before optimizing' if k == 0 else
                            f'iteration {k}: total error {history[min(k, len(history) - 1)]:.0f}',
                            loc='left', fontsize=11, weight='bold')
            if a == 1.0:
                world.clear()
                rows, columns = grid.l.shape
                x0, y0 = grid.corner
                world.imshow(1 - grid.probabilities(), cmap='gray', vmin=0, vmax=1, origin='lower',
                             extent=(x0, x0 + columns * grid.cell, y0, y0 + rows * grid.cell))
                world.set(xlim=(-3.5, 11), ylim=(-3.5, 8), xticks=[], yticks=[])
                world.set_title(f'the map from these poses. average pose error {error:.2f} m',
                                loc='left', fontsize=10)
            gif.add(hold=10 if a == 1.0 else 1)
    gif.save(OUT)


if __name__ == '__main__':
    main()
