"""Drive a loop or a figure eight. The driver may use Gazebo's clean /odom, the filters may not.

ros2 run my_robot drive_path --ros-args -p path:=eight -p robot:=turtlebot3
"""
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from my_robot.geometry import normalize_angle

PATHS = {
    'loop': [(8, 0), (8, 5), (0, 5), (0, 0), (2, 0)],
    'eight': [(2, 0), (4, 3), (6, 3), (7, 1.5), (6, 0), (4, 0), (2, 3), (0, 3), (-1, 1.5), (0, 0), (2, 0)],
}
ROBOTS = {'my_robot': (1.0, 0.5), 'turtlebot3': (0.4, 0.2)}  # size of the path, speed [m/s]


class DrivePath(Node):
    def __init__(self):
        super().__init__('drive_path')
        self.size, self.speed = ROBOTS[self.declare_parameter('robot', 'my_robot').value]
        self.corners = self.size * np.array(PATHS[self.declare_parameter('path', 'loop').value])
        self.goal = 0
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        dx, dy = self.corners[self.goal] - [p.x, p.y]
        if np.hypot(dx, dy) < 0.5 * self.size:
            self.goal += 1
        twist = Twist()
        if self.goal < len(self.corners):
            error = normalize_angle(np.arctan2(dy, dx) - 2 * np.arctan2(q.z, q.w))
            twist.linear.x = self.speed
            twist.angular.z = float(np.clip(2 * error, -1, 1))
        self.cmd.publish(twist)
        if self.goal == len(self.corners):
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
