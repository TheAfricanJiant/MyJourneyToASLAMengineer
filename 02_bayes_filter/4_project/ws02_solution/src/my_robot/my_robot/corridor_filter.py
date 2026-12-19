"""Where in the corridor am I? A 1D Bayes filter on /odom_noisy and /door."""
import matplotlib
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool

from my_robot.bayes import correct, predict
from my_robot.corridor import DOOR_WIDTH, DOORS, LENGTH, likelihood
from my_robot.motion_model import get_motion, noise_sizes

matplotlib.use('Agg')  # draw to a file, no window
import matplotlib.pyplot as plt  # noqa: E402

CELL = 0.05  # [m]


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
        self.create_subscription(Odometry, 'odom_noisy', self.on_odom, 10)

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
