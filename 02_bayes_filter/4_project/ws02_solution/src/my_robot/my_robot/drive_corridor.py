"""Drive slowly along the corridor, then stop."""
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

DISTANCE = 9.0  # [m]
SPEED = 0.3     # [m/s]


class DriveCorridor(Node):
    def __init__(self):
        super().__init__('drive_corridor')
        self.start = None
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if self.start is None:
            self.start = p.x
        done = p.x - self.start >= DISTANCE
        twist = Twist()
        if not done:
            twist.linear.x = SPEED
            twist.angular.z = -p.y - 2.0 * q.z  # small steering to stay in the middle
        self.cmd.publish(twist)
        if done:
            self.get_logger().info('end of the corridor')
            raise SystemExit


def main():
    rclpy.init()
    try:
        rclpy.spin(DriveCorridor())
    except (KeyboardInterrupt, SystemExit, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
