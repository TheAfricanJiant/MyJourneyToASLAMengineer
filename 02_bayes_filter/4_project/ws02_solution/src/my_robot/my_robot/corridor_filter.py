"""Where in the corridor am I? A 1D Bayes filter on /odom_noisy and /door."""
import os

import matplotlib
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool

from my_robot.bayes import correct, predict
from my_robot.corridor import DOOR_WIDTH, DOORS, LENGTH, likelihood
from my_robot.motion_model import get_motion, noise_sizes

LIVE = bool(os.environ.get('DISPLAY'))      # a screen: show the belief live
matplotlib.use('TkAgg' if LIVE else 'Agg')  # no screen: only save belief.png
import matplotlib.pyplot as plt  # noqa: E402

CELL = 0.05  # [m]


def make_plot(ax):
    """The doors in grey, then the belief (blue) and the true position (red)."""
    for door in DOORS:
        ax.axvspan(door - DOOR_WIDTH / 2, door + DOOR_WIDTH / 2, color='0.88')
    truth = ax.axvline(0, color='tab:red', linewidth=2, label='true position')
    ax.set(xlim=(0, LENGTH), xlabel='position in the corridor [m]', ylabel='belief')
    ax.plot([], [], color='tab:blue', linewidth=6, alpha=0.6, label='belief')
    ax.legend(loc='lower right', bbox_to_anchor=(1, 1), ncol=2, frameon=False)
    return {'ax': ax, 'truth': truth, 'fill': None}


def show_belief(parts, positions, belief, true_x, steps):
    """Draw the newest belief. Small, so the filter misses no message."""
    ax = parts['ax']
    if parts['fill'] is not None:
        parts['fill'].remove()
    parts['fill'] = ax.fill_between(positions, belief, color='tab:blue', alpha=0.6)
    parts['truth'].set_xdata([true_x, true_x])
    ax.set_ylim(0, max(0.03, 1.15 * belief.max()))
    best = positions[belief.argmax()]
    ax.set_title(f'after {steps} steps: best guess {best:.2f} m, true {true_x:.2f} m'
                 if steps else 'start: no idea where I am', loc='left')


class CorridorFilter(Node):
    def __init__(self):
        super().__init__('corridor_filter')
        self.positions = np.arange(0, LENGTH + CELL / 2, CELL)
        # No idea where I am: every cell gets the same chance (the prior of sheet 2)
        self.belief = np.ones(len(self.positions)) / len(self.positions)
        self.old = np.zeros(3)   # /odom_noisy starts at zero
        self.door = None
        self.true_x = None
        self.history = []        # (belief, true x) after every step
        self.create_subscription(Bool, 'door', self.on_door, 10)
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 10)
        self.create_subscription(Odometry, 'odom_noisy', self.on_odom, 100)
        if LIVE:
            self.fig, ax = plt.subplots(figsize=(9, 3.5))
            self.parts = make_plot(ax)
            self.fig.tight_layout()
            plt.show(block=False)
            self.create_timer(0.2, self.update_plot)

    def update_plot(self):
        if self.history:
            belief, true_x = self.history[-1]
            show_belief(self.parts, self.positions, belief, true_x, len(self.history) - 1)
            self.fig.canvas.draw_idle()
            self.fig.canvas.flush_events()

    def on_door(self, msg):
        self.door = msg.data

    def on_truth(self, msg):
        self.true_x = msg.pose.pose.position.x  # only to check the answer
        if not self.history:
            self.history.append((self.belief, self.true_x))

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = np.array([p.x, p.y, 2 * np.arctan2(q.z, q.w)])
        motion = get_motion(self.old, pose)
        self.old = pose
        if self.door is None or self.true_x is None:
            return

        # Predict with the motion. Sigma can't be much smaller than a cell
        sigma = max(noise_sizes(*motion)[1], CELL / 2)
        self.belief = predict(self.belief, self.positions, motion[1], sigma)
        # Correct with the door sensor
        self.belief = correct(self.belief, likelihood(self.door, self.positions))

        self.history.append((self.belief, self.true_x))
        if len(self.history) % 10 == 0:
            best = self.positions[self.belief.argmax()]
            self.get_logger().info(f'best guess {best:.2f} m   true {self.true_x:.2f} m')

    def save_plot(self):
        if len(self.history) < 5:
            return
        rows = np.linspace(0, len(self.history) - 1, 5).astype(int)
        fig, axes = plt.subplots(5, 1, figsize=(8, 8), sharex=True)
        for ax, i in zip(axes, rows):
            belief, true_x = self.history[i]
            for door in DOORS:
                ax.axvspan(door - DOOR_WIDTH / 2, door + DOOR_WIDTH / 2, color='0.9')
            ax.fill_between(self.positions, belief, color='tab:blue', alpha=0.6)
            ax.axvline(true_x, color='tab:red', linewidth=2)
            ax.set_ylim(0, max(0.03, 1.15 * belief.max()))
            ax.set_title(f'after {i} steps' if i else 'start: no idea', loc='left', fontsize=10)
            ax.set_ylabel('belief')
        axes[-1].set_xlabel('position in the corridor [m]    (blue: belief, red: true position, grey: doors)')
        fig.tight_layout()
        fig.savefig('belief.png', dpi=120)
        print('Saved belief.png')


def main():
    rclpy.init()
    node = CorridorFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.save_plot()


if __name__ == '__main__':
    main()
