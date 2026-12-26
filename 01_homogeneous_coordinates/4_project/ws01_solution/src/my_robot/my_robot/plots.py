"""All the drawing for pose_tracker.py. A helper: just import it."""
import os

import matplotlib
import numpy as np

LIVE = bool(os.environ.get('DISPLAY'))      # a screen: show the plot live
matplotlib.use('TkAgg' if LIVE else 'Agg')  # no screen: only save path.png
import matplotlib.pyplot as plt  # noqa: E402

RED_BOX = (2.0, 1.0)


def make_plot(ax):
    """Empty plot: the red box, and one line for each path."""
    true_line, = ax.plot([], [], color='0.7', linewidth=7, label='true path (Gazebo)')
    my_line, = ax.plot([], [], color='tab:blue', linewidth=2, label='my matrices')
    robot, = ax.plot([], [], 'o', color='tab:blue', markersize=9)
    ax.plot(*RED_BOX, 's', color='tab:red', markersize=14, label='red box')
    ax.set(xlabel='x [m]', ylabel='y [m]', title='Pose from my own wheel odometry',
           xlim=(-0.4, 2.4), ylim=(-0.5, 1.5))
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)
    ax.legend(loc='upper left')
    return true_line, my_line, robot


def show_paths(lines, my_path, true_path):
    """Move the lines to the newest paths. Cheap, so no wheel message is missed."""
    true_line, my_line, robot = lines
    if true_path:
        true_line.set_data(*np.array(true_path).T)
    if my_path:
        my_line.set_data(*np.array(my_path).T)
        robot.set_data([my_path[-1][0]], [my_path[-1][1]])


class PathPlot:
    """Live window while the node runs (if there is a screen), path.png at the end.

    It only reads the two lists, so the node just keeps appending to them.
    """

    def __init__(self, node, my_path, true_path):
        self.my_path, self.true_path = my_path, true_path
        if LIVE:
            self.fig, ax = plt.subplots(figsize=(7, 5))
            self.lines = make_plot(ax)
            plt.show(block=False)
            node.create_timer(0.2, self.update)

    def update(self):
        show_paths(self.lines, self.my_path, self.true_path)
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()

    def save(self):
        if not self.my_path:
            return
        fig, ax = plt.subplots(figsize=(7, 5))
        show_paths(make_plot(ax), self.my_path, self.true_path)
        fig.savefig('path.png', dpi=130, bbox_inches='tight')
        print('Saved path.png')
