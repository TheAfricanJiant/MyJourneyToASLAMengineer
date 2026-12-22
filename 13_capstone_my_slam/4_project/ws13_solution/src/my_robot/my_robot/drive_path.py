"""Drive through the house. The driver may use the true pose, the filters and maps may not."""
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from my_robot.geometry import normalize_angle

# One lap, with a look into both rooms, and then the start again
PATH = [(2.6, 0), (2.6, 2.5), (2.6, 0), (8, 0), (8, 5.1), (5.6, 5.1), (5.6, 2.5), (5.6, 5.1), (0, 5.1), (0, 0), (6, 0)]
SPEED = 0.5  # [m/s]


class DrivePath(Node):
    def __init__(self):
        super().__init__('drive_path')
        self.goal = 0
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'ground_truth', self.on_pose, 10)

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        dx, dy = PATH[self.goal] - np.array([p.x, p.y])
        if np.hypot(dx, dy) < 0.2:
            self.goal += 1
        twist = Twist()
        if self.goal < len(PATH):
            error = normalize_angle(np.arctan2(dy, dx) - 2 * np.arctan2(q.z, q.w))
            twist.linear.x = SPEED * max(0.0, np.cos(error)) if abs(error) < 0.25 else 0.0  # first turn, then drive
            twist.angular.z = float(np.clip(5 * error, -1.2, 1.2))
        self.cmd.publish(twist)
        if self.goal == len(PATH):
            self.get_logger().info('path done')
            raise SystemExit


def main():
    rclpy.init()
    try:
        rclpy.spin(DrivePath())
    except (KeyboardInterrupt, SystemExit, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
