"""Range, bearing and id of the pillars near the robot, with noise.

A real robot would find the pillars with a camera or lidar. Here the true pose is used
to calculate what such a sensor would see. The filter never gets the true pose.
After every /odom_noisy message there is one /landmarks message: [id, range, bearing, id, ...]
This is the same as the ODOMETRY and SENSOR lines of the course data.
"""
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from my_robot.geometry import normalize_angle
from my_robot.world import BLIND_STEPS, MAX_RANGE, PILLARS, SIGMA_BEARING, SIGMA_RANGE


class LandmarkSensor(Node):
    def __init__(self):
        super().__init__('landmark_sensor')
        self.use_blind = self.declare_parameter('blind', True).value
        self.rng = np.random.default_rng()
        self.truth = None
        self.step = 0
        self.pub = self.create_publisher(Float64MultiArray, 'landmarks', 10)
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 10)
        self.create_subscription(Odometry, 'odom_noisy', self.on_step, 10)

    def on_truth(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.truth = (p.x, p.y, 2 * np.arctan2(q.z, q.w))

    def on_step(self, _):
        self.step += 1
        seen = []
        if self.truth and not (self.use_blind and self.step in BLIND_STEPS):
            x, y, theta = self.truth
            for number, (px, py) in PILLARS.items():
                distance = np.hypot(px - x, py - y)
                if distance < MAX_RANGE:
                    bearing = np.arctan2(py - y, px - x) - theta
                    seen += [float(number), distance + self.rng.normal(0, SIGMA_RANGE),
                             normalize_angle(bearing + self.rng.normal(0, SIGMA_BEARING))]
        self.pub.publish(Float64MultiArray(data=seen))


def main():
    rclpy.init()
    try:
        rclpy.spin(LandmarkSensor())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
