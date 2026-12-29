"""Drive one lap around the pillars. The driver may use Gazebo's clean /odom, the filter may not."""
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from my_robot.geometry import normalize_angle

CORNERS = [(8, 0), (8, 5), (0, 5), (0, 0), (2, 0)]  # one lap, then a bit further
SPEED = 0.5  # [m/s]


class DrivePath(Node):
    def __init__(self):
        super().__init__('drive_path')
        self.goal = 0
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        dx, dy = CORNERS[self.goal][0] - p.x, CORNERS[self.goal][1] - p.y
        if np.hypot(dx, dy) < 0.5:
            self.goal += 1
        twist = Twist()
        if self.goal < len(CORNERS):
            error = normalize_angle(np.arctan2(dy, dx) - 2 * np.arctan2(q.z, q.w))
            twist.linear.x = SPEED
            twist.angular.z = float(np.clip(2 * error, -1, 1))
        self.cmd.publish(twist)
        if self.goal == len(CORNERS):
            self.get_logger().info('lap done')
            raise SystemExit


def main():
    rclpy.init()
    try:
        rclpy.spin(DrivePath())
    except (KeyboardInterrupt, SystemExit, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
