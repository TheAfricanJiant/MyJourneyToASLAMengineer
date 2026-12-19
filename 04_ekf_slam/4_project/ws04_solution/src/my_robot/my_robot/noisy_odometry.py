"""/odom -> /odom_noisy. Gazebo's odometry is too clean, so add noise that we know."""
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from my_robot.motion_model import get_motion, sample_motion

STEP = 0.1  # one noisy step for every 0.1 m or 0.1 rad


class NoisyOdometry(Node):
    def __init__(self):
        super().__init__('noisy_odometry')
        self.rng = np.random.default_rng()
        self.old = None
        self.noisy = np.zeros(3)
        self.pub = self.create_publisher(Odometry, 'odom_noisy', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = np.array([p.x, p.y, 2 * np.arctan2(q.z, q.w)])
        if self.old is None:
            self.old = pose
        r1, t, r2 = get_motion(self.old, pose)
        if t < STEP and abs(r1 + r2) < STEP:
            return
        self.noisy = sample_motion(self.noisy, (r1, t, r2), self.rng)
        self.old = pose

        msg.pose.pose.position.x, msg.pose.pose.position.y = self.noisy[:2]
        msg.pose.pose.orientation.z = np.sin(self.noisy[2] / 2)
        msg.pose.pose.orientation.w = np.cos(self.noisy[2] / 2)
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(NoisyOdometry())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
